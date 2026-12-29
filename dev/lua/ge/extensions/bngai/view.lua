-- Real Drivers. Copyright 2026 Thomas-TP. CC BY-NC-SA 4.0, see https://github.com/Thomas-TP/real-drivers
-- In-game view of what the mod knows: corrected map, and what one driver sees and expects.
-- Console: extensions.load("bngai_view") bngai_view.show(true)   |   bngai_view.follow(<vehicle id>)
local M = {}
local on, watched = false, nil
local rows, received = {}, -9
local clock = 0
local function rgb(r, g, b, a) return ColorF(r, g, b, a or 1) end
local mapping, reach = false, 200
local CLASS = {motorway = {0.9, 0, 0}, highway = {1, 0.3, 0.3}, lane = {0.6, 1, 1}, alley = {0.7, 1, 0.3}, ramp = {1, 0.55, 0}, main = {0.1, 0.35, 1}, avenue = {0.6, 0, 0.9}, road = {0, 0.7, 1}, street = {0, 0.7, 0.3}, service = {0.7, 0.7, 0.7}, track = {0.7, 0.55, 0.35}}
local RULE = {stop = {1, 0, 0}, yield = {1, 0.6, 0}, light = {0, 1, 0}, priority = {0.2, 0.4, 1}}
local STATE = {seen = {0, 1, 0}, remembered = {1, 0.8, 0}, unknown = {1, 0, 0}}
local LABEL = {seen = 'vue', remembered = 'souvenir', unknown = 'pas vue'}

function M.receive(id, json) if id == watched then rows, received = jsonDecode(json) or {}, clock end end

local function vehicleCode(id, code) local v = id and getObjectByID(id) if v then v:queueLuaCommand(code) end end
function M.follow(id)
  vehicleCode(watched, 'if bngai_observer then bngai_observer.stop() end')
  watched, rows = id, {}
  if on then vehicleCode(id, 'extensions.load("bngai_perception") extensions.load("bngai_prediction") extensions.load("bngai_observer") bngai_observer.start({view = true})') end
end
function M.show(state)
  if state and not on then
    extensions.load('bngai_roadmap')
    if bngai_roadmap.level ~= getCurrentLevelIdentifier() then bngai_roadmap.build() end
    on = true
    local v = getPlayerVehicle(0)
    M.follow(watched or v and v:getID())
  elseif not state and on then
    M.follow(nil)
    on = false
  end
end

local function label(pos, text, c)
  debugDrawer:drawTextAdvanced(pos, String(text), ColorF(1, 1, 1, 1), true, false, ColorI(c[1] * 160, c[2] * 160, c[3] * 160, 200))
end

-- Only the map, for pictures from above.
function M.mapOnly(state, across) mapping, reach = state, (across or 200) * 0.75 end

local function drawMap(cam, flat)
  local nodes = map.getMap().nodes
  local up = vec3(0, 0, flat and 1.5 or 0.35)
  local function near(p, d) if flat then return (p - cam):z0():squaredLength() < d * d end return p:squaredDistance(cam) < d * d end
  local labelled = {}
  for a, set in pairs(bngai_roadmap.edges) do
    local n = nodes[a]
    if n and near(n.pos, flat and reach or 200) then
      for b, r in pairs(set) do if nodes[b] then
        local p, q = n.pos, nodes[b].pos
        local d = (q - p):normalized()
        local side = vec3(d.y, -d.x, 0) * (r.oneWay and 0 or 0.8)
        local c = CLASS[r.class]
        debugDrawer:drawLineInstance(p + side + up, q + side + up, 5, rgb(c[1], c[2], c[3], 0.8))
        local mid = (p + q) * 0.5 + side * 2 + vec3(0, 0, 0.8)
        local free = true
        for _, l in ipairs(labelled) do if l:squaredDistance(mid) < (flat and reach * 0.12 or 14) ^ 2 then free = false break end end
        if free and near(mid, flat and reach or 70) then labelled[#labelled + 1] = mid label(mid, string.format('%d', r.limit * 3.6 + 0.5), c) end
      end end
      for from, rule in pairs(bngai_roadmap.approaches[a] or {}) do
        local c = RULE[rule.rule]
        if c and nodes[from] then
          local d = (nodes[from].pos - n.pos):normalized()
          debugDrawer:drawSphere(n.pos + d * (n.radius + 2) + up, (rule.from == 'guess' and 0.35 or 0.7) * (flat and reach / 60 or 1), rgb(c[1], c[2], c[3], 0.9))
        end
      end
    end
  end
end

local function drawSigns(cam)
  for _, s in ipairs(bngai_roadmap.signs) do if (s.pos - cam):z0():length() < reach then
    local c = s.road and {0.8, 0.8, 0} or {1, 0, 1}
    label(s.pos + vec3(0, 0, 3), s.kind .. (s.value or ''), c)
    debugDrawer:drawLineInstance(s.pos + vec3(0, 0, 3), s.pos + s.travel * reach * 0.08 + vec3(0, 0, 3), 4, rgb(c[1], c[2], c[3]))
  end end
end

local function drawMind()
  if clock - received > 1 then return end
  for _, r in ipairs(rows) do
    local v = getObjectByID(r.id)
    if v and v:getActive() then
      local c = STATE[r.state]
      label(v:getPosition() + vec3(0, 0, 2.4), LABEL[r.state], c)
      if r.at then debugDrawer:drawSphere(vec3(r.at[1], r.at[2], r.at[3] + 1.8), 0.35, rgb(c[1], c[2], c[3], 0.8)) end
      for _, p in ipairs(r.paths or {}) do
        local last
        for i, q in ipairs(p.pts) do
          local at = vec3(q[1], q[2], q[3] + 0.5)
          if last then debugDrawer:drawLineInstance(last, at, 2 + 8 * p.p, rgb(1, 1, 0, 0.25 + 0.7 * p.p)) end
          if i % 2 == 0 then debugDrawer:drawSphere(at, 0.15 + 0.25 * p.p, rgb(1, 1, 0, 0.25 + 0.7 * p.p)) end
          last = at
        end
        if last and #r.paths > 1 then label(last + vec3(0, 0, 0.5), string.format('%d%%', p.p * 100 + 0.5), {0.6, 0.6, 0}) end
      end
    end
  end
end

function M.onPreRender(dt)
  if mapping then local cam = core_camera.getPosition() drawMap(cam, true) drawSigns(cam) return end
  if not on then return end
  clock = clock + dt
  drawMap(core_camera.getPosition())
  drawMind()
end
function M.onVehicleSwitched(_, new) if on and new and new > 0 then M.follow(new) end end
function M.onClientEndMission() on, watched, rows = false, nil, {} end
return M
