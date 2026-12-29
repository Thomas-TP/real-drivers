-- Real Drivers. Copyright 2026 Thomas-TP. CC BY-NC-SA 4.0, see https://github.com/Thomas-TP/real-drivers
-- What the scenery shows around the roads: painted lines, surface, buildings. None of it is in the game's road map.
local M = {}
local CELL = 25
local lines, surfaces, buildings

local function key(x, y) return math.floor(x / CELL) .. ':' .. math.floor(y / CELL) end
local function put(grid, x, y, v) local k = key(x, y) local c = grid[k] if not c then c = {} grid[k] = c end c[#c + 1] = v end

local function paintKind(m)
  if m:find('parking') then return 'parking' end
  if m:find('zebra_diagonal') or m:find('slashes') or m:find('chevron') then return 'hatch' end
  if m:find('zebra') or m:find('crossing') then return 'crossing' end
  if m:find('triangle') then return 'teeth' end
  if m:find('line') and not m:find('checkered') and not m:find('chaulk') and not m:find('tram') and not m:find('outline') then
    if m:find('thick') then return 'thick' end
    if m:find('dash') or m:find('broken') or m:find('discontinue') then return 'dashed' end
    return 'solid'
  end
end
local function surfaceKind(m)
  if m:find('line') or m:find('marking') or m:find('edge') or m:find('crack') or m:find('rubber') or m:find('tread') or m:find('skid') then return end
  if m:find('dirt') or m:find('gravel') or m:find('mud') or m:find('sand') then return 'dirt' end
  if m:find('asphalt') or m:find('concrete') or m:find('m_road') or m:find('cobble') or m:find('road%d') or m:find('road_patches') then return 'paved' end
end

function M.read()
  lines, surfaces, buildings = {}, {}, {}
  local stats = {lines = 0, surfaces = 0, buildings = 0}
  for _, name in ipairs(scenetree.findClassObjects('DecalRoad')) do
    local o = scenetree.findObject(name)
    local m = o and tostring(o.material or ''):lower() or ''
    local paint, surface = paintKind(m), surfaceKind(m)
    if paint or surface then
      local n = o:getNodeCount()
      local prev, prevW
      for i = 0, n - 1 do
        local p, w = vec3(o:getNodePosition(i)), o:getNodeWidth(i)
        if prev then
          local len = prev:distance(p)
          if len > 0.01 then
            local s = {a = prev, b = p, kind = paint or surface, yellow = m:find('yellow') ~= nil, w = (w + prevW) * 0.5, whole = nil}
            local steps = math.max(1, math.ceil(len / (CELL * 0.6)))
            local seen = {}
            for k = 0, steps do
              local q = lerp(prev, p, k / steps)
              local c = key(q.x, q.y)
              if not seen[c] then seen[c] = true put(paint and lines or surfaces, q.x, q.y, s) end
            end
            if paint then stats.lines = stats.lines + 1 else stats.surfaces = stats.surfaces + 1 end
          end
        end
        prev, prevW = p, w
      end
    end
  end
  for _, id in ipairs(scenetree.findClassObjects('TSStatic')) do
    local o = scenetree.findObject(id)
    local s = o and tostring(o.shapeName or ''):lower() or ''
    if s:find('building') or s:find('house') or s:find('apartment') or s:find('shop') or s:find('church') then
      if not s:find('sign') and not s:find('light') then
        local p = o:getPosition()
        put(buildings, p.x, p.y, vec3(p))
        stats.buildings = stats.buildings + 1
      end
    end
  end
  M.stats = stats
  return stats
end

local function around(grid, p, reach, f)
  for x = math.floor((p.x - reach) / CELL), math.floor((p.x + reach) / CELL) do
    for y = math.floor((p.y - reach) / CELL), math.floor((p.y + reach) / CELL) do
      local c = grid[x .. ':' .. y]
      if c then for _, v in ipairs(c) do f(v) end end
    end
  end
end

-- Painted lines met when crossing the road at p, d = driving direction: list of {side offset (+ right), kind, yellow}.
function M.section(p, d, reach)
  local r, out, seen = vec3(d.y, -d.x, 0), {}, {}
  around(lines, p, reach, function(s)
    if seen[s] then return end
    seen[s] = true
    if s.kind ~= 'solid' and s.kind ~= 'dashed' and s.kind ~= 'thick' then return end
    local ax, bx = (s.a - p):dot(d), (s.b - p):dot(d)
    if ax * bx > 0 or math.abs(s.a.z - p.z) > 4 then return end
    local u = (s.b - s.a):z0():normalized()
    if math.abs(u:dot(d)) < 0.9 then return end
    local k = ax / (ax - bx)
    local off = lerp(s.a, s.b, k):dot(r) - p:dot(r)
    if math.abs(off) <= reach then out[#out + 1] = {off, s.kind, s.yellow} end
  end)
  table.sort(out, function(x, y) return x[1] < y[1] end)
  return out
end

-- Paint lying across the lane near p (stop bar, give-way teeth, crossing), looking along d.
function M.across(p, d, half, back, ahead)
  local r, found, seen = vec3(d.y, -d.x, 0), {}, {}
  around(lines, p, math.max(back, ahead) + half, function(s)
    if seen[s] then return end
    seen[s] = true
    if s.kind == 'dashed' or s.kind == 'parking' or s.kind == 'hatch' or math.abs(s.a.z - p.z) > 4 then return end
    local u = (s.b - s.a):z0()
    local len = u:length()
    if len < 0.8 then return end
    local flat = math.abs(u:dot(d)) / len
    if flat > 0.45 then return end
    local mid = (s.a + s.b) * 0.5 - p
    local along, side = mid:dot(d), mid:dot(r)
    if along > -back and along < ahead and side > -half * 0.35 and side < half + 1 then
      found[#found + 1] = {kind = s.kind, along = along, side = side, len = len, w = s.w}
    end
  end)
  return found
end

function M.surface(p)
  local best, dist
  around(surfaces, p, 8, function(s)
    if math.abs(s.a.z - p.z) < 4 then
      local x = clamp(p:xnormOnLine(s.a, s.b), 0, 1)
      local gap = (lerp(s.a, s.b, x) - p):z0():length() - s.w * 0.5
      if gap < 1.5 and (not dist or gap < dist) then best, dist = s.kind, gap end
    end
  end)
  return best
end

-- Buildings within reach, counted per 15 m block so that one house made of many pieces counts once.
function M.builtUp(p, reach)
  local blocks, n = {}, 0
  around(buildings, p, reach, function(b)
    if (b - p):z0():squaredLength() < reach * reach then
      local k = math.floor(b.x / 15) .. ':' .. math.floor(b.y / 15)
      if not blocks[k] then blocks[k] = true n = n + 1 end
    end
  end)
  return n
end

function M.hasKind(p, reach, kind)
  local n = 0
  around(lines, p, reach, function(s) if s.kind == kind and ((s.a + s.b) * 0.5 - p):z0():length() < reach then n = n + 1 end end)
  return n
end
return M
