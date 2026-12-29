-- Real Drivers. Copyright 2026 Thomas-TP. CC BY-NC-SA 4.0, see https://github.com/Thomas-TP/real-drivers
-- What this driver knows about the other vehicles. A driver only knows what they had a chance to see:
-- walls and lorries hide things, noticing takes time, mirrors are checked now and then, distances are misjudged,
-- and something out of sight is remembered for a few seconds as if it had kept moving.
local M = {}

local RATE = 0.1        -- seconds between two looks
local RANGE = 300       -- metres
local MEMORY = 7        -- seconds something unseen is remembered
local HORIZON = 0.0012  -- radians: smaller than this cannot be told from the background

M.tracks = {}
M.stats = {rays = 0, looks = 0, cpu = 0, cpuMax = 0}
-- One person's eyes; `attention` below 1 is a distracted driver.
M.person = {attention = 1, distanceError = 0.07, mirrorEvery = 6, omniscient = false}

local now, nextLook = 0, 0
local mirrorUntil, nextMirror = 0, 2
local shoulderUntil, shoulderSide = 0, 1 -- a real look over the shoulder, as when joining a motorway: covers the blind spot, near and far
local gaze = 0 -- where the head points, radians left(+) / right(-) of the car's axis
local clock = (hptimer or HighPerfTimer)()
local eye, fwd, left, up, rel, probe, ray = vec3(), vec3(), vec3(), vec3(), vec3(), vec3(), vec3()

local function gaussian() return math.sqrt(-2 * math.log(math.random() + 1e-9)) * math.cos(6.2832 * math.random()) end

local function sizeOf(t)
  if not t.length then
    t.length = obj:getObjectInitialLength(t.id) or 4.5
    t.width = obj:getObjectInitialWidth(t.id) or 1.9
    t.height = obj:getObjectInitialHeight(t.id) or 1.5
  end
end

-- Does vehicle o stand between the eye and point p? Cars are low enough to look over or through; tall ones hide.
local function hiddenBehind(o, size, p, dist, mid)
  if size.height < 1.75 then return false end
  local ox, oy = mid.x - eye.x, mid.y - eye.y
  local dx, dy = (p.x - eye.x) / dist, (p.y - eye.y) / dist
  local along = ox * dx + oy * dy
  if along < 1 or along > dist - 1 then return false end
  local aside = math.abs(ox * dy - oy * dx)
  local c = math.abs(o.dirVec.x * dx + o.dirVec.y * dy)
  return aside < size.width * 0.5 * c + size.length * 0.5 * math.sqrt(math.max(0, 1 - c * c))
end

-- Share of the target (0..1) the driver has a free line to: middle, both ends.
local function visibleShare(target, t, objects, dist)
  local open = 0
  local half = t.length * 0.42
  for i = -1, 1 do
    probe:setAdd2(M.middle[t.id], target.dirVec * (half * i))
    probe.z = probe.z + t.height * 0.55
    ray:setSub2(probe, eye)
    local d = ray:length()
    ray:setScaled(1 / d)
    M.stats.rays = M.stats.rays + 1
    local free = obj:castRayStatic(eye, ray, d) >= d - 0.6
    if free then
      for id, o in pairs(objects) do
        if id ~= t.id and id ~= objectId then
          local size = M.sizes[id]
          if size and hiddenBehind(o, size, probe, d, M.middle[id]) then free = false break end
        end
      end
    end
    if free then open = open + 1 end
  end
  return open / 3
end
M.sizes = {}
M.middle = {} -- the place the game gives for a vehicle is not its middle: 3 m off for a lorry, 0.4 m to the side for some

-- How quickly something in this direction gets noticed (per second), and through what.
local function zoneOf(angle, dist)
  local a = math.abs(angle - gaze)
  if a < 0.6 then return 3.5, 'front' end                         -- looked at directly
  local body = math.abs(angle)
  if body < 1.75 then return 2.2, 'side' end                    -- corner of the eye
  if now < shoulderUntil and body < 2.5 and angle * shoulderSide > 0 then return 2.5, 'shoulder' end
  if now < mirrorUntil then
    if body > 2.79 then return 5, 'mirror' end                  -- inside mirror
    if body > 2.36 and dist > 5 then return 4, 'mirror' end     -- door mirrors; what is left is the blind spot
    if dist < 9 then return 1.6, 'shoulder' end                 -- a glance over the shoulder, not always long enough
  elseif body > 2.79 and dist < 25 then return 0.25, 'mirror' end
  return 0, 'blind'
end

local function look(dt)
  local objects = mapmgr.getObjects()
  fwd:set(obj:getDirectionVectorXYZ()) up:set(obj:getDirectionVectorUpXYZ()) left:setCross(up, fwd)
  eye:set(obj:getObjectCenterPositionXYZ(objectId))
  eye:setAddScaled(eye, up, obj:getInitialHeight() * 0.28)
  eye:setAddScaled(eye, fwd, math.max(0, obj:getInitialLength() * 0.5 - 2.3)) -- in a bus or a lorry one sits at the front
  local person = M.person

  if now >= nextMirror then
    mirrorUntil = now + 0.6 + math.random() * 0.5
    nextMirror = now + person.mirrorEvery * (0.6 + 0.8 * math.random()) / math.max(0.3, person.attention)
  end

  for id, o in pairs(objects) do
    if id ~= objectId and not M.sizes[id] then local s = {id = id} sizeOf(s) M.sizes[id] = s end
    if id ~= objectId then
      M.middle[id] = M.middle[id] or vec3()
      M.middle[id]:set(obj:getObjectCenterPositionXYZ(id))
    end
  end

  for id, o in pairs(objects) do if id ~= objectId then
    local mid = M.middle[id]
    rel:setSub2(mid, eye)
    local dist = rel:length()
    local t = M.tracks[id]
    if dist < RANGE then
      local angle = math.atan2(rel:dot(left), rel:dot(fwd))
      if dist < 140 and o.states and o.states.lightbar == 2 then mirrorUntil = math.max(mirrorUntil, now + 0.3) end -- where is it?
      local rate, zone = zoneOf(angle, dist)
      local size = M.sizes[id]
      if person.omniscient then rate, zone = 1000, 'front' end
      local share = rate > 0 and (person.omniscient and 1 or visibleShare(o, size, objects, dist)) or 0
      local apparent = share * math.max(size.width, size.height) / dist
      if share > 0 and apparent > HORIZON then
        if not t then
          t = {id = id, known = false, notice = 0, need = 0.35 + math.random() * 1.1, bias = gaussian() * person.distanceError,
            pos = vec3(), vel = vec3(), dir = vec3(), accel = 0, length = size.length, width = size.width, height = size.height, since = now}
          M.tracks[id] = t
        end
        -- big, near and moving things catch the eye sooner
        local pull = clamp(apparent / 0.03, 0.15, 2) * (1 + math.min(1, (o.vel - obj:getVelocity()):length() / 25) * 0.4)
        -- a siren is heard long before it is seen
        local bar = o.states and o.states.lightbar
        if bar == 2 or bar == 1 and o.vel:squaredLength() > 100 then
          t.sirenAt = now
          pull = pull * 3
        end
        t.siren = now - (t.sirenAt or -9) < 1.5
        -- what comes straight at us and grows without moving aside is noticed first of all
        if math.abs(angle) < 0.12 and o.vel:dot(rel) < -0.8 * dist * o.vel:length() and o.vel:squaredLength() > 9 then pull = pull * 2.5 end
        t.notice = t.notice + rate * pull * person.attention * dt
        if t.notice >= t.need or person.omniscient then
          local fresh = not t.known
          t.known = true
          t.bias = t.bias * 0.97 + gaussian() * person.distanceError * 0.24 -- the misjudgement drifts slowly
          local err = person.omniscient and 0 or clamp(t.bias, -0.25, 0.25) * clamp((dist - 6) / 40, 0, 1) -- close up, people judge well
          local step = now - (t.seen or now)
          local speed = o.vel:length()
          if not fresh and step > 0.02 and step < 0.6 then
            local k = math.min(1, step / 0.4)
            t.accel = t.accel + ((speed - t.speed) / step - t.accel) * k
          end
          -- nobody steers that one any more: it has hit something (no brake stops a car that fast), or it slides along sideways.
          -- The game tells of the damage a moment after the jolt; a jolt without any is only a car put somewhere else
          if not fresh and step > 0.02 and step < 0.6 then
            if t.speed > 5 and (speed - t.speed) / step < -14 then t.joltAt = now end
            if (o.damage or 0) > (t.damage or 0) + 100 then t.hurtAt = now end
          end
          if t.joltAt and t.hurtAt and now - t.joltAt < 0.7 and now - t.hurtAt < 0.7 or speed > 2.5 and math.abs(o.vel:dot(o.dirVec)) < 0.92 * speed then t.wildAt = now end
          t.wild = speed > 0.3 and now - (t.wildAt or -9) < 2.5
          t.speed = speed
          -- how far is hard to judge, in which lane is not: the error goes along his way, not along our line of sight
          local along = o.dirVec:dot(rel) / dist
          if math.abs(along) > 0.6 then t.pos:setAddScaled(mid, o.dirVec, err * dist * (along > 0 and 1 or -1)) else t.pos:setAddScaled(mid, rel, err) end
          t.vel:set(o.vel)
          -- far away, closing speed is only felt once the image visibly grows (about 0.003 rad/s)
          local closing = -(o.vel - obj:getVelocity()):dot(rel) / dist
          t.closingFelt = person.omniscient or size.width * math.abs(closing) / (dist * dist) > 0.003
          t.dir:set(o.dirVec)
          -- the game passes the indicator on only now and then: remember it for a moment, as one does with a blinking light
          local blink = not (o.states and o.states.hazard_enabled) and o.states and o.states.turnsignal or 0
          if math.abs(blink) > 0.3 then t.signal, t.signalAt = blink, now
          elseif not t.signal or now - (t.signalAt or -9) > 0.8 then t.signal = 0 end
          t.hazard = o.states and o.states.hazard_enabled and true or false
          t.damage = o.damage
          if speed > 2 then t.droveUp = true end
          if speed < 0.4 then t.stoppedSince = t.stoppedSince or now else t.stoppedSince = nil end
          t.seen, t.zone, t.visible, t.share = now, zone, true, share
          t.first = t.first or now
        end
      elseif t then t.visible = false if not t.known then t.notice = math.max(0, t.notice - dt) end
      end
    elseif t then t.visible = false end
  end end

  for id, t in pairs(M.tracks) do
    if not objects[id] then M.tracks[id] = nil
    elseif not t.visible and t.known then
      -- imagined to carry on as before, but not through the one that hides it: behind that one it drives as fast as that one
      for _, u in pairs(M.tracks) do
        if u ~= t and u.visible and u.known then
          local rx, ry = u.pos.x - t.pos.x, u.pos.y - t.pos.y
          local lon = rx * t.dir.x + ry * t.dir.y
          if lon > 0 and lon < (u.length + t.length) * 0.5 + 2 + t.speed * 0.8 and math.abs(-rx * t.dir.y + ry * t.dir.x) < 2 and u.dir:dot(t.dir) > 0.5 and u.speed < t.speed then
            t.vel:setScaled2(t.dir, u.speed) t.speed = u.speed
          end
        end
      end
      t.pos:setAddScaled(t.pos, t.vel, dt)
      if now - t.seen > MEMORY then M.tracks[id] = nil end
    end
  end
end

-- Turn the head: left(+) / right(-) radians, for junctions and before changing lane.
function M.setGaze(angle) gaze = clamp(angle, -1.6, 1.6) end
function M.checkMirrors(seconds) mirrorUntil = math.max(mirrorUntil, now + (seconds or 0.8)) end
function M.lookOver(side, seconds) shoulderUntil, shoulderSide = math.max(shoulderUntil, now + seconds), side end -- 1 left, -1 right
-- Does this one, by standing or driving there, hide the place x, y from us?
function M.hides(t, x, y)
  if t.height < 1.75 then return false end
  local dx, dy = x - eye.x, y - eye.y
  local d = math.sqrt(dx * dx + dy * dy)
  if d < 2 then return false end
  dx, dy = dx / d, dy / d
  local ox, oy = t.pos.x - eye.x, t.pos.y - eye.y
  local along = ox * dx + oy * dy
  if along < 1 or along > d - 1 then return false end
  local c = math.abs(t.dir.x * dx + t.dir.y * dy)
  return math.abs(ox * dy - oy * dx) < t.width * 0.5 * c + t.length * 0.5 * math.sqrt(math.max(0, 1 - c * c))
end
function M.knows(id) local t = M.tracks[id] return t and t.known and t or nil end
function M.time() return now end

function M.update(dt)
  now = now + dt
  if now < nextLook then return false end
  clock:stopAndReset()
  look(RATE + (now - nextLook))
  nextLook = now + RATE
  local ms = clock:stop()
  M.stats.looks, M.stats.cpu, M.stats.cpuMax = M.stats.looks + 1, M.stats.cpu + ms, math.max(M.stats.cpuMax, ms)
  return true
end

function M.reset()
  table.clear(M.tracks) table.clear(M.sizes) table.clear(M.middle)
  now, nextLook, mirrorUntil, nextMirror, gaze, shoulderUntil = 0, math.random() * RATE, 0, math.random() * M.person.mirrorEvery, 0, 0
  M.stats = {rays = 0, looks = 0, cpu = 0, cpuMax = 0}
end

return M
