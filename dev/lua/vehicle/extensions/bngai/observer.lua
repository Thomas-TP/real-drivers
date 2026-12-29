-- Real Drivers. Copyright 2026 Thomas-TP. CC BY-NC-SA 4.0, see https://github.com/Thomas-TP/real-drivers
-- Runs the eyes and the prediction in a vehicle without touching its driving.
-- Used to measure both, and to feed the in-game view.
local M = {}
local eyes, future = extensions.bngai_perception, extensions.bngai_prediction
local on, measuring, viewing = false, false, false
local pending, score, nextGuess, nextView = {}, {}, 0, 0
local last, jumped = {}, {}
local worst = {}
local MARKS = {1, 2, 3, 5}
local cpu, cpuMax, guesses = 0, 0, 0
local clock = (hptimer or HighPerfTimer)()

-- Nearest known vehicle in front of t, in its lane.
function M.leader(t)
  local best, speed
  for id, o in pairs(eyes.tracks) do if id ~= t.id and o.known then
    local rx, ry = o.pos.x - t.pos.x, o.pos.y - t.pos.y
    local ahead = rx * t.dir.x + ry * t.dir.y
    if ahead > 0 and ahead < 90 and math.abs(rx * t.dir.y - ry * t.dir.x) < 1.7 and math.abs(o.pos.z - t.pos.z) < 4 then
      local gap = ahead - (t.length + o.length) * 0.5
      if not best or gap < best then best, speed = gap, math.max(0, o.vel:dot(t.dir)) end
    end
  end end
  return best, speed
end

local function add(mark, name, err)
  local k = name .. mark
  score[k] = score[k] or {}
  table.insert(score[k], err)
end

local function guess(now)
  for id, t in pairs(eyes.tracks) do
    if t.known and t.visible then
      clock:stopAndReset()
      local paths = future.predict(t, M.leader)
      local ms = clock:stop()
      cpu, cpuMax, guesses = cpu + ms, math.max(cpuMax, ms), guesses + 1
      if measuring and t.speed > 1 and t.speed < 70 and now - (jumped[id] or -9) > 1 then
        table.insert(pending, {id = id, at = now, pos = vec3(t.pos), vel = vec3(t.vel), paths = paths})
      end
      t.paths = paths
    end
  end
end

local function check(now)
  local objects = mapmgr.getObjects()
  -- the traffic system moves far cars elsewhere; what was foreseen for them means nothing any more
  for id, o in pairs(objects) do
    local l = last[id]
    if l and l.pos:distance(o.pos) > 4 + 70 * (now - l.at) then jumped[id] = now end
    if l then l.pos:set(o.pos) l.at = now else last[id] = {pos = vec3(o.pos), at = now} end
  end
  for i = #pending, 1, -1 do
    local g = pending[i]
    local o = objects[g.id]
    local due = MARKS[(g.done or 0) + 1]
    if not o or not due or jumped[g.id] and jumped[g.id] >= g.at then table.remove(pending, i)
    elseif now >= g.at + due then
      g.done = (g.done or 0) + 1
      local real, k = eyes.middle[g.id] or o.pos, due / future.STEP
      if now - g.at - due < 0.1 then
        add(due, 'straight', real:distance(g.pos + g.vel * (now - g.at)))
        local best = math.huge
        for _, p in ipairs(g.paths) do best = math.min(best, real:distance(p.points[k].pos)) end
        add(due, 'likeliest', real:distance(g.paths[1].points[k].pos))
        add(due, 'any', best)
        if due == 3 then worst[#worst + 1] = {err = best, id = g.id, at = {g.pos.x, g.pos.y}, v = g.vel:length() * 3.6, vEnd = o.vel:length() * 3.6, vGuess = g.paths[1].points[k].speed * 3.6, n = #g.paths, off = g.paths[1].offRoad, moved = real:distance(g.pos), guessed = g.paths[1].points[k].pos:distance(g.pos)} end
      end
    end
  end
end

local function view()
  local list = {}
  for id, o in pairs(mapmgr.getObjects()) do if id ~= objectId and o.pos:distance(obj:getPosition()) < 250 then
    local t = eyes.tracks[id]
    local row = {id = id, state = not (t and t.known) and 'unknown' or t.visible and 'seen' or 'remembered', zone = t and t.zone}
    if t and t.known then
      row.at = {t.pos.x, t.pos.y, t.pos.z}
      row.paths = {}
      for i, p in ipairs(t.paths or {}) do
        local pts = {} for _, q in ipairs(p.points) do pts[#pts + 1] = {q.pos.x, q.pos.y, q.pos.z} end
        row.paths[i] = {p = p.p, pts = pts}
      end
    end
    list[#list + 1] = row
  end end
  obj:queueGameEngineLua(string.format('if bngai_view then bngai_view.receive(%d, %q) end', objectId, jsonEncode(list)))
end

function M.updateGFX(dt)
  if not on then return end
  if not mapmgr.mapData then mapmgr.requestMap() end
  eyes.update(dt)
  local now = eyes.time()
  if now >= nextGuess then nextGuess = now + (measuring and 0.5 or 0.2) guess(now) end
  if measuring then check(now) end
  if viewing and now >= nextView then nextView = now + 0.1 view() end
end

function M.start(options)
  options = options or {}
  eyes.reset()
  for k, v in pairs(options.person or {}) do eyes.person[k] = v end
  on, measuring, viewing = true, options.measure or false, options.view or false
  last, jumped, worst = {}, {}, {}
  pending, score, nextGuess, nextView, cpu, cpuMax, guesses = {}, {}, 0, 0, 0, 0, 0
end
function M.stop() on = false end

function M.report(key)
  local out = {map = future.hasMap(), tracks = {}, guesses = guesses, guessMs = guesses > 0 and cpu / guesses or 0, guessMsMax = cpuMax,
    looks = eyes.stats.looks, lookMs = eyes.stats.looks > 0 and eyes.stats.cpu / eyes.stats.looks or 0, lookMsMax = eyes.stats.cpuMax, error = {}}
  for id, t in pairs(eyes.tracks) do out.tracks[tostring(id)] = {known = t.known, visible = t.visible, zone = t.zone, first = t.first, x = t.pos.x, y = t.pos.y, dist = t.pos:distance(obj:getPosition())} end
  for k, v in pairs(score) do
    table.sort(v)
    local sum = 0 for _, e in ipairs(v) do sum = sum + e end
    out.error[k] = {n = #v, mean = sum / #v, median = v[math.ceil(#v / 2)], p90 = v[math.ceil(#v * 0.9)]}
  end
  table.sort(worst, function(x, y) return x.err > y.err end)
  out.worst = {} for i = 1, 14 do out.worst[i] = worst[i * 3 - 2] end
  obj:queueGameEngineLua(string.format('bngai_main.onReport(%q, %q)', key, jsonEncode(out)))
end

return M
