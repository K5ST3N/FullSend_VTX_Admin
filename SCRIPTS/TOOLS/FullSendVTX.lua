local toolName = "TNS|1 VTX|TNE"
-- Channel / power menu. Talks MSP over CRSF to the connected Betaflight FC only;
-- band, channel and power tables are read from the drone itself.

local MSP_VTX_CONFIG, MSP_SET_VTX_CONFIG = 88, 89
local MSP_VTXTABLE_BAND, MSP_VTXTABLE_POWER = 137, 138
local MSP_EEPROM_WRITE = 250
local TIMEOUT, MAXTRY = 150, 8            -- 1.5 s, 8 attempts

local seq, queue, cur = 0, {}, nil
local rx = nil
local cfg, bands, powers = nil, {}, {}
local sel = { band = 1, ch = 1, pow = 1 }
local items, focus = {}, 1
local msg, msgCol, saving = "", "dim", false
local linked = false
local C

-- ---------- MSP ----------
local function request(cmd, data, cb)
  queue[#queue + 1] = { cmd = cmd, data = data or {}, cb = cb, try = 0 }
end

local function send(r)
  -- status(1) size(1) cmd(1) data; 8 bytes per CRSF chunk
  local body = { #r.data, r.cmd }
  for i = 1, #r.data do body[#body + 1] = r.data[i] end
  local frames, i = {}, 1
  while i <= #body do
    local f = { 0xC8, 0xEA, 32 + seq + (i == 1 and 16 or 0) }
    seq = (seq + 1) % 16
    for _ = 1, 7 do
      if i <= #body then f[#f + 1] = body[i]; i = i + 1 end
    end
    frames[#frames + 1] = f
  end
  r.frames, r.kind = frames, (#r.data > 0) and 0x7C or 0x7A
end

local function receive(d)
  if d[1] ~= 0xEA or d[2] ~= 0xC8 or not d[3] then return end
  local st, i = d[3], 4
  local s = st % 16
  if math.floor(st / 16) % 2 == 1 then
    rx = { size = d[4] or 0, cmd = d[5], err = st >= 128, buf = {}, seq = s }
    i = 6
  else
    if not rx or s ~= (rx.seq + 1) % 16 then rx = nil return end
    rx.seq = s
  end
  while i <= #d and #rx.buf < rx.size do rx.buf[#rx.buf + 1] = d[i]; i = i + 1 end
  if #rx.buf >= rx.size then
    local r = rx
    rx = nil
    -- table replies carry their index: ignore late answers to an earlier request
    local late = cur and (cur.cmd == MSP_VTXTABLE_BAND or cur.cmd == MSP_VTXTABLE_POWER)
      and not r.err and r.buf[1] ~= cur.data[1]
    if cur and r.cmd == cur.cmd and not late then
      local cb = cur.cb
      cur = nil
      if cb then cb(r.buf, r.err) end
    end
  end
end

-- ---------- goggles (ELRS backpack) ----------
-- "Send VTx" of the ExpressLRS module passes the channel to a backpack in the goggles.
-- With its band left on, ELRS would send that channel to every drone that connects,
-- so the band is always switched off again afterwards.
local STD = { { 5865, 5845, 5825, 5805, 5785, 5765, 5745, 5725 }, { 5733, 5752, 5771, 5790, 5809, 5828, 5847, 5866 },
  { 5705, 5685, 5665, 5645, 5885, 5905, 5925, 5945 }, { 5740, 5760, 5780, 5800, 5820, 5840, 5860, 5880 },
  { 5658, 5695, 5732, 5769, 5806, 5843, 5880, 5917 }, { 5362, 5399, 5436, 5473, 5510, 5547, 5584, 5621 } }
-- state: nil = still looking, true = backpack found, false = none; on = ELRS band may be on
local bp = { scan = 0, on = false }

local function parseField(d)
  local f = { id = d[3], type = (d[6] or 0) % 64 }
  local i, name = 7, ""
  while (d[i] or 0) ~= 0 do name = name .. string.char(d[i]); i = i + 1 end
  f.name = name
  i = i + 1
  if f.type == 9 then                          -- selection: skip the options
    while (d[i] or 0) ~= 0 do i = i + 1 end
    i = i + 1
  end
  f.value = d[i]
  return f
end

local function bpAsk(frames, ok, fail, max)
  bp.ask = { frames = frames, ok = ok, fail = fail, max = max or 6, try = 0, i = #frames + 1, at = -1000 }
end

local function bpFrame(c, d)
  local a = bp.ask
  if not a or d[2] ~= 0xEE then return end
  local f
  if c == 0x29 then
    local i = 3
    while (d[i] or 0) ~= 0 do i = i + 1 end
    f = { device = true, elrs = d[i + 1] == 69 and d[i + 2] == 76 and d[i + 3] == 82 and d[i + 4] == 83,
      count = d[i + 13] or 0 }
  else f = parseField(d) end
  local go = a.ok(f)
  if go then
    bp.ask = nil
    go()
  end
end

local function bpRead(id) return { 0x2C, { 0xEE, 0xEF, id, 0 } } end
local function bpWrite(id, v) return { 0x2D, { 0xEE, 0xEF, id, v } } end

-- write a setting and read it back until it is right
local function bpSet(id, v, go, fail, max)
  bpAsk({ bpWrite(id, v), bpRead(id) }, function(f) return f.id == id and f.value == v and go end, fail, max)
end

-- search finished; the result goes to the SD card for troubleshooting
local function bpFound(state, why)
  bp.state, bp.why = state, why
  local f = io.open("/LOGS/backpack.txt", "w")
  if f then
    io.write(f, why .. "\n" .. table.concat(bp.names, "\n") .. "\n")
    io.close(f)
  end
  local go = bp.waiting
  bp.waiting = nil
  if go then go()
  end
end

local function bpScan(id)
  if id > bp.count then return bpFound(false, "kein Backpack-Menue") end
  bpAsk({ bpRead(id) }, function(f)
    return f.id == id and function()
      bp.names[#bp.names + 1] = id .. " " .. f.type .. " " .. f.name .. " = " .. tostring(f.value)
      if f.type == 11 and string.sub(f.name, 1, 9) == "VTX Admin" then bp.vtx = id
      elseif bp.vtx and id == bp.vtx + 1 and string.sub(f.name, 1, 4) == "Band" then
        bp.band, bp.enabled = id, (f.value or 0) > 0      -- "Band", since ELRS 4.1 "Band/Enable"
      elseif bp.vtx and id == bp.vtx + 2 and f.name == "Channel" then bp.ch = id
      elseif bp.vtx and id == bp.vtx + 3 and f.name == "Pwr Lvl" then bp.pow = id
      elseif bp.vtx and id == bp.vtx + 5 and f.name == "Send VTx" then bp.send = id
      elseif f.type == 11 and string.sub(f.name, 1, 8) == "Backpack" then
        if bp.band and bp.ch and bp.pow and bp.send then return bpFound(true, "ok") end
        return bpFound(false, "VTX Admin unvollstaendig")
      end
      bpScan(id + 1)
    end
  end, function() bpFound(false, "keine Antwort auf Feld " .. id) end)
end

local function bpFind()
  bp.names, bp.vtx, bp.band, bp.ch, bp.pow, bp.send = {}, nil, nil, nil, nil, nil
  bpAsk({ { 0x28, { 0x00, 0xEA } } }, function(f)
    return f.device and function()
      bp.count = f.count
      if f.elrs then bpScan(1) else bpFound(false, "kein ExpressLRS-Modul") end
    end
  end, function() bpFound(false, "Modul antwortet nicht") end, 5)
end

-- done(true) when the channel went out and the ELRS band is off again
local function bpSend(band, ch, done)
  local function off(sent)
    bpSet(bp.band, 0, function() bp.on, bp.enabled = false, false; done(sent) end,
      function() bp.on = false; done(false, true) end, 20)
  end
  local function stop() off(false) end
  bp.on = true
  bpSet(bp.pow, 0, function()
    bpSet(bp.ch, ch, function()
      bpSet(bp.band, band, function()
        bpAsk({ bpWrite(bp.send, 1) }, function(f)
          return f.id == bp.send and f.value == 2 and function()
            bp.wait = getTime() + 300          -- ELRS repeats it three times within 2 s
            bp.later = function() off(true) end
          end
        end, stop)
      end, stop)
    end, stop)
  end, stop)
end

local function bpPump(now)
  if bp.wait then
    if now < bp.wait then return end
    local f = bp.later
    bp.wait, bp.later = nil, nil
    f()
  end
  local a = bp.ask
  if not a then return end
  if a.i <= #a.frames then
    if now - a.at < 6 then return end          -- ELRS handles one request at a time
    local f = a.frames[a.i]
    if crossfireTelemetryPush() and crossfireTelemetryPush(f[1], f[2]) then a.i, a.at = a.i + 1, now end
  elseif now - a.at > 40 then
    if a.try >= a.max then bp.ask = nil; a.fail()
    else a.try, a.i = a.try + 1, 1 end
  end
end

local function pump()
  for _ = 1, 20 do
    local c, d = crossfireTelemetryPop()
    if c == nil then break end
    if c == 0x7B then receive(d)
    elseif c == 0x29 or c == 0x2B then bpFrame(c, d) end
  end
  local now = getTime()
  if cur == nil and #queue == 0 then bpPump(now) end
  if cur == nil and #queue > 0 then
    cur = table.remove(queue, 1)
    cur.at = 0
  end
  if cur then
    if cur.frames and #cur.frames > 0 then
      if crossfireTelemetryPush() and crossfireTelemetryPush(cur.kind, cur.frames[1]) then
        table.remove(cur.frames, 1)
        cur.at = now
      end
    elseif cur.at == 0 or now - cur.at > TIMEOUT then
      if cur.try >= MAXTRY then
        cur, queue, rx = nil, {}, nil
        saving = false
        msg, msgCol = "Keine Antwort - NEU LADEN drücken", "red"
      else
        cur.try = cur.try + 1
        send(cur)
      end
    end
  end
end

-- ---------- data ----------
local function text(buf, from, n)
  local s = ""
  for i = from, from + n - 1 do
    local b = buf[i] or 32
    if b >= 32 and b < 127 then s = s .. string.char(b) end
  end
  return (string.gsub(s, "%s+$", ""))
end

local function loadBand(n)
  request(MSP_VTXTABLE_BAND, { n }, function(b, err)
    if err or b[1] ~= n then return end
    local ln = b[2]
    local band = { letter = text(b, 3 + ln, 1), freq = {} }
    local cnt = b[5 + ln] or 0
    for i = 1, cnt do
      local p = 6 + ln + (i - 1) * 2
      band.freq[i] = (b[p] or 0) + (b[p + 1] or 0) * 256
    end
    bands[n] = band
  end)
end

local function readConfig(b, err)
  if err or #b < 9 then return false end
  cfg = { type = b[1], band = b[2], ch = b[3], pow = b[4], pit = b[5],
    freq = b[6] + b[7] * 256, ready = b[8] == 1,
    nb = b[13] or 0, nc = b[14] or 0, np = b[15] or 0 }
  return true
end

local function reload()
  queue, cur, rx, cfg, bands, powers = {}, nil, nil, nil, {}, {}
  saving, focus = false, 1
  msg, msgCol = "Lese Drohne aus ...", "dim"
  request(MSP_VTX_CONFIG, nil, function(b, err)
    if not readConfig(b, err) or cfg.type == 255 or cfg.type == 0 or cfg.nb == 0 then
      cfg = nil
      msg, msgCol = "Kein steuerbarer VTX gefunden", "red"
      return
    end
    sel.band, sel.ch, sel.pow = math.max(cfg.band, 1), math.max(cfg.ch, 1), math.max(cfg.pow, 1)
    loadBand(sel.band)
    for i = 1, cfg.np do
      request(MSP_VTXTABLE_POWER, { i }, function(p, e)
        if not e and p[1] == i then powers[i] = text(p, 5, p[4] or 0) end
      end)
    end
    for i = 1, cfg.nb do if i ~= sel.band then loadBand(i) end end
    request(MSP_VTX_CONFIG, nil, function(b2, e2)
      readConfig(b2, e2)
      if cfg.type == 5 then msg, msgCol = "Digital: Kanal meist nur in der Brille", "yel"
      elseif not cfg.ready then msg, msgCol = "VTX nicht bereit (Akku dran?)", "yel"
      else msg, msgCol = "Bereit", "grn" end
      if bp.state == nil and not bp.ask and cfg.type ~= 5 then bpFind() end
    end)
  end)
end

local function disarmed()
  local fm = getValue("FM")
  if type(fm) ~= "string" or fm == "" then return false end
  local t = string.sub(fm, -1)
  return fm ~= "!FS!" and (t == "*" or t == "!" or t == "?")
end

-- withGoggles: hand the channel to a backpack in the goggles as well
local function apply(withGoggles)
  if not cfg or saving or cur or #queue > 0 then return end
  if not bands[sel.band] or (bands[sel.band].freq[sel.ch] or 0) == 0 then
    msg, msgCol = "Kanal nicht verfügbar", "red" return
  end
  if not disarmed() then msg, msgCol = "Nur wenn die Drohne GESICHERT ist", "red" return end
  saving = true
  msg, msgCol = "Sende ...", "yel"
  local want = { band = sel.band, ch = sel.ch, pow = sel.pow }
  local code = (want.band - 1) * 8 + want.ch - 1
  local function fail(t) saving = false; msg, msgCol = t, "red" end
  request(MSP_SET_VTX_CONFIG, { code, 0, want.pow, cfg.pit }, function(_, e1)
    if e1 then return fail("Drohne hat abgelehnt") end
    request(MSP_EEPROM_WRITE, nil, function(_, e2)
      if e2 then return fail("Speichern abgelehnt") end
      request(MSP_VTX_CONFIG, nil, function(b, e3)
        if not readConfig(b, e3) or cfg.band ~= want.band or cfg.ch ~= want.ch or cfg.pow ~= want.pow then
          return fail("Prüfung fehlgeschlagen")
        end
        local row = STD[want.band]
        local same = row and row[want.ch] == bands[want.band].freq[want.ch]
        local function byHand(why)
          local function done()
            saving = false
            msg, msgCol = "Gespeichert - Brille umstellen!" .. (why and " (" .. why .. ")" or ""), "grn"
          end
          if not (bp.band and bp.enabled) then return done() end
          bp.on = true                         -- or ELRS puts its own channel back on the next connect
          bpSet(bp.band, 0, function() bp.on, bp.enabled = false, false; done() end, function()
            bp.on, saving = false, false
            msg, msgCol = "VTX Admin im ExpressLRS-Tool ausschalten!", "red"
          end, 20)
        end
        local function goggles()
          if not withGoggles then return byHand() end
          if not same then return byHand("andere Bandtabelle") end
          if not bp.state then return byHand("Funke ohne Backpack") end
          msg, msgCol = "Gespeichert, sende an die Brille ...", "yel"
          bpSend(want.band, want.ch, function(sent, stuck)
            saving = false
            if stuck then msg, msgCol = "VTX Admin im ExpressLRS-Tool ausschalten!", "red"
            elseif sent then msg, msgCol = "Gespeichert, auch an die Brille gesendet", "grn"
            else byHand("Senden fehlgeschlagen") end
          end)
        end
        if cfg.type == 5 then byHand(withGoggles and "digital" or nil)
        elseif bp.state == nil and bp.ask then
          msg, msgCol = "Gespeichert, einen Moment noch ...", "yel"
          bp.waiting = goggles
        else goggles() end
        playTone(1400, 120, 30)
        playTone(1900, 160, 0)
      end)
    end)
  end)
end

-- ---------- UI ----------
local function button(x, y, w, h, kind, val, label, sub, subCol, on, now)
  items[#items + 1] = { x = x, y = y, w = w, h = h, kind = kind, val = val }
  local foc = focus == #items
  lcd.drawFilledRectangle(x, y, w, h, on and C.blu or C.panel)
  if now then lcd.drawFilledRectangle(x, y + h - 4, w, 4, C.txt) end
  if foc then
    lcd.drawRectangle(x, y, w, h, C.txt)
    lcd.drawRectangle(x + 1, y + 1, w - 2, h - 2, C.txt)
  end
  local fg = on and C.bg or C.txt
  if sub then
    lcd.drawText(x + math.floor(w / 2), y + 2, label, MIDSIZE + CENTER + fg)
    lcd.drawText(x + math.floor(w / 2), y + h - 21, sub, SMLSIZE + CENTER + (on and C.bg or subCol))
  else
    lcd.drawText(x + math.floor(w / 2), y + math.floor(h / 2) - 10, label, BOLD + CENTER + fg)
  end
end

local function draw()
  local W = LCD_W
  local M = math.floor(W / 2)
  lcd.clear(C.bg)
  lcd.drawFilledRectangle(0, 36, W, 2, C.blu)
  lcd.drawText(12, 5, "VTX", MIDSIZE + C.txt)
  lcd.drawText(66, 10, model.getInfo().name or "", BOLD + C.dim)
  if cfg then
    local b = bands[cfg.band]
    lcd.drawText(W - 12, 10, string.format("Jetzt %s%d  %d MHz  %s", b and b.letter or "?", cfg.ch,
      cfg.freq, powers[cfg.pow] or ""), BOLD + RIGHT + C.txt)
  end
  items = {}
  if not linked then
    lcd.drawText(M, 130, "Keine Verbindung zur Drohne", MIDSIZE + CENTER + C.txt)
    lcd.drawText(M, 168, "Drohne einschalten, passendes Modell wählen", SMLSIZE + CENTER + C.dim)
    return
  end
  if not cfg then
    lcd.drawText(M, 130, msg, MIDSIZE + CENTER + C[msgCol])
    button(M - 80, 200, 160, 42, "reload", 0, "NEU LADEN")
    return
  end
  local n = math.min(cfg.nb, 8)
  local bw = math.floor((W - 24 - (n - 1) * 6) / n)
  for i = 1, n do
    button(12 + (i - 1) * (bw + 6), 46, bw, 36, "band", i, bands[i] and bands[i].letter or "..",
      nil, nil, sel.band == i, cfg.band == i)
  end
  local fr = bands[sel.band] and bands[sel.band].freq or {}
  local cw = math.floor((W - 24 - 18) / 4)
  for i = 1, math.min(cfg.nc, 8) do
    local f = fr[i] or 0
    local ok = f >= 5725 and f <= 5875
    button(12 + ((i - 1) % 4) * (cw + 6), 90 + math.floor((i - 1) / 4) * 58, cw, 52, "ch", i, tostring(i),
      f > 0 and (f .. " MHz") or "...", ok and C.dim or C.yel,
      sel.ch == i, cfg.band == sel.band and cfg.ch == i)
  end
  local np = math.min(cfg.np, 8)
  if np > 0 then
    local pw = math.floor((W - 24 - (np - 1) * 6) / np)
    for i = 1, np do
      button(12 + (i - 1) * (pw + 6), 208, pw, 36, "pow", i, powers[i] or "..", nil, nil,
        sel.pow == i, cfg.pow == i)
    end
  end
  button(12, 254, 110, 36, "reload", 0, "NEU LADEN")
  local busy = saving or cur ~= nil or #queue > 0
  button(134, 254, 162, 36, "both", 0, "MIT BRILLE")
  button(W - 172, 254, 160, 36, "send", 0, busy and "WARTE ..." or "SENDEN", nil, nil, not busy)
  lcd.drawText(12, 298, msg, SMLSIZE + C[msgCol])
  if #msg <= 40 then lcd.drawText(W - 12, 298, "Gelb: außerhalb 5725-5875 MHz", SMLSIZE + RIGHT + C.dim) end
end

local function press(it)
  if not it then return end
  if it.kind == "reload" then
    if not saving then
      if bp.state == false then bp.state = nil end
      reload()
    end
  elseif it.kind == "send" then apply(false)
  elseif it.kind == "both" then apply(true)
  elseif not saving then sel[it.kind] = it.val end
end

local function init()
  C = { bg = lcd.RGB(11, 13, 17), panel = lcd.RGB(24, 29, 36), txt = lcd.RGB(240, 243, 248),
    dim = lcd.RGB(140, 150, 164), blu = lcd.RGB(64, 160, 255),
    yel = lcd.RGB(255, 216, 74), red = lcd.RGB(255, 60, 50), grn = lcd.RGB(110, 210, 120) }
end

-- finishes an interrupted transfer (ELRS band off); true when there is nothing left to do
local function tidy()
  if not bp.on then return true end
  bp.waiting = nil
  cur, queue = nil, {}
  pump()
  return not bp.on
end

local leaving = false

local function run(event, touch)
  if event == EVT_VIRTUAL_EXIT and bp.on then leaving = true end
  if leaving then
    if tidy() then return 1 end
    msg, msgCol = "Moment, räume noch auf ...", "yel"
    draw()
    return 0
  end
  local l = (getRSSI() or 0) > 0
  if l and not linked then linked = true; reload() end
  if not l and linked then
    linked, cfg, cur, queue, rx, saving = false, nil, nil, {}, nil, false
    bp.waiting = nil
  end
  if linked or bp.on then pump() end
  if event == EVT_VIRTUAL_EXIT then return 1 end
  if event == EVT_TOUCH_TAP and touch then
    for i, it in ipairs(items) do
      if touch.x >= it.x and touch.x < it.x + it.w and touch.y >= it.y and touch.y < it.y + it.h then
        focus = i
        press(it)
        break
      end
    end
  elseif #items > 0 then
    if event == EVT_VIRTUAL_NEXT then focus = focus % #items + 1
    elseif event == EVT_VIRTUAL_PREV then focus = (focus - 2) % #items + 1
    elseif event == EVT_VIRTUAL_ENTER then press(items[focus]) end
  end
  draw()
  return 0
end

return { init = init, run = run, tidy = tidy }
