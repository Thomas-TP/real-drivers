-- Real Drivers. Copyright 2026 Thomas-TP. CC BY-NC-SA 4.0, see https://github.com/Thomas-TP/real-drivers
-- Starts by itself: whenever the game's traffic runs, our drivers take its wheels. One switch turns that off, and is remembered.
local M = {}
local FILE = 'settings/bngai.json'
local NAME = 'Real Drivers' -- filled in by release/build.py
local wanted = true

local function running() return gameplay_traffic and gameplay_traffic.getState() == 'on' end
local function take()
  if not wanted then return end
  extensions.load('bngai_traffic')
  if not bngai_traffic.isOn() then bngai_traffic.start() end
end
local function give() if bngai_traffic and bngai_traffic.isOn() then bngai_traffic.stop() end end

function M.set(state)
  wanted = state and true or false
  jsonWriteFile(FILE, {on = wanted}, true)
  if not wanted then give() elseif running() then take() end
  ui_message(NAME .. (wanted and ': on' or ': off'), 4, 'bngai')
end
function M.toggle() M.set(not wanted) end
function M.isWanted() return wanted end

function M.onTrafficStarted() take() end
function M.onTrafficStopped() give() end
function M.onExtensionLoaded()
  local kept = jsonReadFile(FILE)
  if kept and kept.on == false then wanted = false end
  if running() then take() end
end
function M.onExtensionUnloaded() give() end

return M
