-- Real Drivers. Copyright 2026 Thomas-TP. CC BY-NC-SA 4.0, see https://github.com/Thomas-TP/real-drivers
-- Puts our driver at the wheel of the game's own traffic.
--   bngai_traffic.start()    bngai_traffic.stop()
local M = {}
local on = false
local driven = {}
local timer = 0
local box = FS:fileExists('/lua/ge/extensions/bngai/blackbox.lua') -- the black box: only in the version we work with

-- Ordinary people differ.
local function gauss() return math.sqrt(-2 * math.log(math.random() + 1e-9)) * math.cos(6.2832 * math.random()) end
local function person()
  local hurry = clamp(gauss() * 0.5, -1, 1.4) -- -1 very calm .. 1.4 in a hurry
  return {
    pace = clamp(1.04 + hurry * 0.09, 0.93, 1.2), headway = clamp(1.25 - hurry * 0.35 + gauss() * 0.1, 0.8, 2),
    accel = clamp(2.8 + hurry * 0.8, 1.9, 4), brake = clamp(2.3 + hurry * 0.5, 1.7, 3.2), lateral = clamp(3.2 + hurry * 0.9, 2.2, 4.6),
    patience = clamp(8 - hurry * 4, 3, 14), gap = clamp(1.5 - hurry * 0.4, 0.9, 2.2),
    rollsStops = clamp(0.25 + hurry * 0.3, 0.02, 0.8), lateYellow = clamp(0.4 + hurry * 0.5, 0, 1), courtesy = clamp(0.65 - hurry * 0.35, 0.15, 0.9), runsRed = clamp(0.01 + hurry * 0.05, 0, 0.1),
    sway = clamp(0.12 + gauss() * 0.05, 0.03, 0.3), wander = 1, launch = true,
  }
end

function M.eachCar(f)
  if not gameplay_traffic then return end
  for id, t in pairs(gameplay_traffic.getTrafficData()) do
    local v = getObjectByID(id)
    if v and t.isAi and id ~= be:getPlayerVehicleID(0) then f(id, v, t) end
  end
end

function M.start()
  extensions.load('bngai_roadmap')
  if bngai_roadmap.level ~= getCurrentLevelIdentifier() then bngai_roadmap.build() else bngai_roadmap.share() end
  on = true
  if box then
    extensions.load('bngai_main')
    extensions.load('bngai_blackbox')
    bngai_blackbox.start()
  end
end
function M.isOn() return on end
function M.personOf(id) return driven[id] end -- the character of the one who drives this car, nil when it is not ours

function M.stop()
  on = false
  if bngai_blackbox then bngai_blackbox.stop() end
  for id in pairs(driven) do local v = getObjectByID(id) if v then v:queueLuaCommand('if bngai_driver then bngai_driver.disable() end') end end
  driven = {}
end

function M.onUpdate(dtReal, dtSim)
  if dtSim <= 0 then return end
  -- our driver takes up the right speed by itself; the game's own push would come on top at a random moment
  if on then M.eachCar(function(id, _, t) if driven[id] and (t.respawnSpeed or 0) > 0 then t.respawnSpeed = nil end end) end
  timer = timer + dtSim
  if timer < 0.09 then return end
  timer = 0
  if on then
    M.eachCar(function(id, v)
      if not driven[id] and v:getActive() then
        driven[id] = person()
        v:queueLuaCommand('extensions.load("bngai_driver") bngai_driver.enable(' .. serialize(driven[id]) .. ')' .. (box and ' bngai_driver.record(true) bngai_driver.keep = true' or '')) -- 45 seconds of notes
      end
    end)
    for id in pairs(driven) do if not getObjectByID(id) then driven[id] = nil end end
  end
end

function M.onClientEndMission() on, driven = false, {} end

return M
