-- Real Drivers. Copyright 2026 Thomas-TP. CC BY-NC-SA 4.0, see https://github.com/Thomas-TP/real-drivers
-- Hands and feet: turns "this curvature, this acceleration" into steering wheel and pedals, for any car.
-- Nothing is known about the car beforehand; how it answers is learned while driving.
local M = {}
local min, max, abs = math.min, math.max, math.abs

local s = {}
function M.reset()
  s = {steer = 0, pedal = 0, gain = s.gain or 0.17, push = 3.5, stop = 8.5, acc = 0, v = nil, sum = 0, held = false, yaw = 0, drag = 0.3}
  M.state = s
end
M.reset()
-- The bend of a wheel turned by x (-1 .. 1) is gain * (x + more * x^3): front wheels turn more and more towards the end.
local more = 0
function M.known(half, full) -- the bends at walking pace with the wheel turned half way and all the way
  local cubic = max(0, (full - 2 * half) / 0.75)
  s.gain, more = full - cubic, cubic / (full - cubic)
end
function M.bendOf(x) return -s.gain * (x + more * x ^ 3) end -- > 0 left
function M.wheelFor(k) -- the other way round
  local want = abs(k) / s.gain
  local x = min(1, want)
  for _ = 1, 3 do x = x - (x + more * x ^ 3 - want) / (1 + 3 * more * x * x) end
  return k > 0 and -min(1, x) or min(1, x)
end

function M.send(steering, throttle, brake, parking)
  input.event('steering', steering, 'FILTER_AI', nil, nil, nil, 'ai')
  input.event('throttle', throttle, 'FILTER_AI', nil, nil, nil, 'ai')
  input.event('brake', brake, 'FILTER_AI', nil, nil, nil, 'ai')
  input.event('parkingbrake', parking, 'FILTER_AI', nil, nil, nil, 'ai')
  M.throttle, M.brake, M.steering, M.parking = throttle, brake, steering, parking
end

M.characteristic = 32 -- m/s: speed at which an ordinary car needs twice the steering for the same bend; a loaded lorry about 20

-- curvature: 1/m, > 0 left. accel: m/s2 wanted. hold: stand still.
function M.drive(dt, v, curvature, accel, hold, quick)
  -- what the car really did
  local raw = s.v and (v - s.v) / max(dt, 1e-3) or 0
  s.v = v
  s.acc = s.acc + (clamp(raw, -15, 12) - s.acc) * min(1, dt / 0.15)
  s.yaw = s.yaw + (-obj:getYawAngularVelocity() - s.yaw) * min(1, dt / 0.1)

  local soft = 1 + (v / M.characteristic) ^ 2
  if v > 5 and abs(s.steer) > 0.04 and abs(s.steer) < 0.5 then
    local seen = abs(s.yaw) / v * soft / (abs(s.steer) + more * abs(s.steer) ^ 3)
    if seen > 0.05 and seen < 0.45 then s.gain = s.gain + (seen - s.gain) * min(1, dt / 4) end
  end
  local want = M.wheelFor(curvature * soft) -- the wheel turns right for positive values
  local rate = (quick and 6 or 2.6) * dt
  s.steer = s.steer + clamp(want - s.steer, -rate, rate)

  -- the slope under the car, felt in the seat: what gravity takes away uphill, and gives downhill
  local nose = obj:getDirectionVector()
  local rolls = obj:getVelocity():dot(nose)
  s.slope = (s.slope or 0) + (9.81 * clamp(nose.z, -0.5, 0.5) - (s.slope or 0)) * min(1, dt / 0.25)
  if (hold or accel <= 0) and v < 0.6 then s.held = true elseif not hold and (accel > 0 or v > 1) then s.held = false end
  if s.held then
    s.pedal, s.sum, s.acc = 0, 0, 0
    M.send(s.steer, 0, 0, 1) -- holding the brake at a standstill would select reverse
    return
  end

  if s.pedal > 0.25 and v > 2 then
    local seen = (s.acc + s.drag + s.slope) / s.pedal
    if seen > 0.8 and seen < 15 then s.push = s.push + (seen - s.push) * min(1, dt / 2.5) end
  elseif s.pedal < -0.15 and v > 4 then
    local seen = (s.acc + s.slope) / s.pedal
    if seen > 4 and seen < 16 then s.stop = s.stop + (seen - s.stop) * min(1, dt / 3) end
  end
  local off = accel - s.acc
  s.sum = clamp(s.sum + off * dt * (off * s.sum < 0 and 2 or 0.5), -1.2, 1.6) -- what was needed a moment ago is forgotten faster than it was learnt
  if hold then s.sum = min(s.sum, 0) end
  local a = accel + s.sum + s.slope
  local pedal
  if a > -s.drag then pedal = clamp((a + s.drag) / max(1.2, s.push), 0, 1)
  else pedal = max(-1, (a + s.drag) / s.stop) end
  if accel < -6 then pedal = -1 end
  -- a foot with feeling: gentle with the wheel turned, and lifting when the driven wheels spin
  if pedal > 0 then
    if v < 14 then pedal = min(pedal, max(1 - 0.65 * clamp((abs(s.steer) - 0.25) / 0.6, 0, 1), 1.3 * (s.slope + s.drag) / max(1.2, s.push))) end -- but a hill needs what it needs
    local spin = (electrics.values.wheelspeed or v) - v * 1.1 - 0.7
    s.spin = max(spin > 0 and clamp(spin / 2, 0, 1) or 0, (s.spin or 0) - dt * 2)
    pedal = pedal * (1 - s.spin)
    if s.pedal > pedal and s.spin > 0.2 then s.pedal = pedal end -- the foot comes off at once
  end
  -- locked wheels neither stop well nor steer: without ABS the foot has to ease off until they turn again;
  -- with ABS (the game says so, the player's ABS setting included) one simply stands on the pedal
  local abs_ = electrics.values.hasABS -- 0 or 1 (and 0 is true in Lua)
  if pedal < 0 and v > 3 and not (abs_ == 1 or abs_ == true) then
    local slowest, count = v, 0
    for i = 0, wheels.wheelCount - 1 do
      local w = wheels.wheels[i]
      if w and not w.isBroken then slowest = min(slowest, abs(w.angularVelocity) * w.radius) count = count + 1 end
    end
    local slip = count > 0 and 1 - slowest / v or 0
    -- the foot remembers where they locked and stays just below: quickly up to there, then feeling its way
    local fine = 0.16
    s.bite = s.bite or 1
    if slip > fine then
      if not s.slipping then s.slipping, s.lockAt = true, s.bite end
      s.bite = s.bite - 8 * min(1, (slip - fine) / 0.25 + 0.25) * dt
    else
      s.slipping = false
      s.bite = s.bite + (s.bite < (s.lockAt or 1) * 0.88 and 5 or 0.5) * dt
    end
    s.bite = clamp(s.bite, 0.15, abs(want) > 0.06 and min(1, (s.lockAt or 1.2) * 0.95 + 0.08) or 1)
    -- the tyres share their grip: what the bend takes is not there for braking; a tail coming round takes more still
    local side = min(0.92, max(abs(curvature) * v * v, abs(s.yaw) * v) / 8.5)
    pedal = max(pedal, -s.bite, -math.sqrt(1 - side * side))
    if s.pedal < pedal then s.pedal = min(0, max(s.pedal, -s.bite)) end
  else s.bite, s.lockAt, s.slipping = 1, nil, nil end
  local speed = accel < -4 and 12 or 4 -- how fast the foot moves
  s.pedal = s.pedal + clamp(pedal - s.pedal, -speed * dt, 3 * dt)
  if pedal < 0 and s.pedal > 0 then s.pedal = 0 end
  if v < 0.4 and accel > 0 and s.pedal < 0 then s.pedal = 0 end -- moving off: a touch of brake now and the gearbox goes backwards
  -- moving off uphill: the handbrake holds the car until the engine pulls, and catches it when it rolls back
  if s.slope > 0.4 and accel > 0 and rolls < 0.25 then
    local pulls = s.pedal * s.push > s.slope + s.drag * 0.5
    if rolls < -0.05 then s.sum = min(1.6, s.sum + dt * 2) end
    if not pulls or rolls < -0.05 then M.send(s.steer, max(0, s.pedal), 0, rolls < -0.3 and 1 or 0.6) return end
  end
  M.send(s.steer, max(0, s.pedal), max(0, -s.pedal), 0)
end

return M
