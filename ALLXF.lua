-- ALLXF Datalink for EdgeTX
-- Version 1.0
--
-- UART runs at 115200 baud, 8N1. Each frame has 10 bytes.
-- [A5 5A] [mode and sensitivity] [axes, 5 bytes] [CRC high] [CRC low]
-- The axis data starts with 4 unused bits. Then come roll, pitch and yaw,
-- each a signed 12-bit value with the low bits first.
-- CRC-16/XMODEM covers the first 8 bytes.

local BAUD = 115200
local TIMEOUT = 50              -- 50 ticks = 500 ms.
local READ_SIZE = 256           -- Max bytes in one EdgeTX read.
local READ_BUDGET = 2 * READ_SIZE + 1 -- The extra byte checks for more data.
local MAX_CANDIDATES = 64       -- Limit CRC checks when noise looks like a header.
local FRAME_SIZE = 10
local SYNC_START = 0xA5
local SYNC = string.char(SYNC_START, 0x5A)

local floor, min = math.floor, math.min
local byte, find, sub = string.byte, string.find, string.sub
local bxor = bit32.bxor

local fragment, fragmentAt = ""
local candidate                 -- Newest frame with a good CRC.
local drainedAt, catchingUp
local yaw, pitch, roll, positionAt

-- This CRC table (0x1021) saves a loop over the 8 bits of each byte.
local crcTable = {
  0, 4129, 8258, 12387, 16516, 20645, 24774, 28903, 33032, 37161, 41290, 45419, 49548, 53677, 57806, 61935,
  4657, 528, 12915, 8786, 21173, 17044, 29431, 25302, 37689, 33560, 45947, 41818, 54205, 50076, 62463, 58334,
  9314, 13379, 1056, 5121, 25830, 29895, 17572, 21637, 42346, 46411, 34088, 38153, 58862, 62927, 50604, 54669,
  13907, 9842, 5649, 1584, 30423, 26358, 22165, 18100, 46939, 42874, 38681, 34616, 63455, 59390, 55197, 51132,
  18628, 22757, 26758, 30887, 2112, 6241, 10242, 14371, 51660, 55789, 59790, 63919, 35144, 39273, 43274, 47403,
  23285, 19156, 31415, 27286, 6769, 2640, 14899, 10770, 56317, 52188, 64447, 60318, 39801, 35672, 47931, 43802,
  27814, 31879, 19684, 23749, 11298, 15363, 3168, 7233, 60846, 64911, 52716, 56781, 44330, 48395, 36200, 40265,
  32407, 28342, 24277, 20212, 15891, 11826, 7761, 3696, 65439, 61374, 57309, 53244, 48923, 44858, 40793, 36728,
  37256, 33193, 45514, 41451, 53516, 49453, 61774, 57711, 4224, 161, 12482, 8419, 20484, 16421, 28742, 24679,
  33721, 37784, 41979, 46042, 49981, 54044, 58239, 62302, 689, 4752, 8947, 13010, 16949, 21012, 25207, 29270,
  46570, 42443, 38312, 34185, 62830, 58703, 54572, 50445, 13538, 9411, 5280, 1153, 29798, 25671, 21540, 17413,
  42971, 47098, 34713, 38840, 59231, 63358, 50973, 55100, 9939, 14066, 1681, 5808, 26199, 30326, 17941, 22068,
  55628, 51565, 63758, 59695, 39368, 35305, 47498, 43435, 22596, 18533, 30726, 26663, 6336, 2273, 14466, 10403,
  52093, 56156, 60223, 64286, 35833, 39896, 43963, 48026, 19061, 23124, 27191, 31254, 2801, 6864, 10931, 14994,
  64814, 60687, 56684, 52557, 48554, 44427, 40424, 36297, 31782, 27655, 23652, 19525, 15522, 11395, 7392, 3265,
  61215, 65342, 53085, 57212, 44955, 49082, 36825, 40952, 28183, 32310, 20053, 24180, 11923, 16050, 3793, 7920
}

local function crcMatches(data, pos)
  local crc = 6452              -- CRC of A5 5A, starting from zero.
  for i = pos + 2, pos + 7 do
    local index = bxor(floor(crc / 256), byte(data, i))
    crc = bxor((crc % 256) * 256, crcTable[index + 1])
  end
  local hi, lo = byte(data, pos + 8, pos + 9)
  return crc == hi * 256 + lo
end

-- Divide the signed value by two. Round half values away from zero.
local function mixerAxis(raw)
  if raw >= 2048 then
    return -floor((4096 - raw + 1) / 2)
  end
  return floor((raw + 1) / 2)
end

local function clearState()
  fragment, fragmentAt = "", nil
  candidate, positionAt = nil, nil
  drainedAt, catchingUp = nil, false
end

local function readBounded()
  local data = ""
  while #data < READ_BUDGET do
    local size = min(READ_SIZE, READ_BUDGET - #data)
    local chunk = serialRead(size)
    if type(chunk) ~= "string" then return nil end
    data = data .. chunk
    -- A short read means EdgeTX has no more bytes ready.
    if #chunk < size then return data, true end
  end
  return data, false
end

local function scanFrames(data, now)
  local carriedBytes = #fragment
  data = fragment .. data
  local size = #data
  local lastCompleteStart = size - FRAME_SIZE + 1
  local cursor, checked = 1, 0
  local frameStart = find(data, SYNC, cursor, true)
  local newestFrameStart
  while frameStart and frameStart <= lastCompleteStart do
    if checked >= MAX_CANDIDATES then return false end
    checked = checked + 1
    if crcMatches(data, frameStart) then
      newestFrameStart = frameStart
      cursor = frameStart + FRAME_SIZE
    else
      -- A real header can start inside these bytes. Try again one byte later.
      cursor = frameStart + 1
    end
    frameStart = cursor <= size and find(data, SYNC, cursor, true)
  end

  -- Keep a split frame. A final A5 can be half of the next header.
  if not frameStart and cursor <= size and byte(data, size) == SYNC_START then
    frameStart = size
  end
  if frameStart then
    fragment = sub(data, frameStart)
    -- Bytes already in the fragment keep their old time.
    if frameStart > carriedBytes then fragmentAt = now end
  else
    fragment, fragmentAt = "", nil
  end

  if newestFrameStart then
    candidate = sub(data, newestFrameStart, newestFrameStart + FRAME_SIZE - 1)
  end
  return true
end

local function init()
  clearState()
  if type(serialRead) ~= "function" or type(setSerialBaudrate) ~= "function" then
    error("ALLXF: serial Lua API missing")
  end
  setSerialBaudrate(BAUD)
end

local function run()
  local now = getTime()

  if drainedAt and (now < drainedAt or now - drainedAt >= TIMEOUT) then
    -- After a long gap, even a frame with a good CRC can be too old.
    clearState()
  elseif fragmentAt and now - fragmentAt >= TIMEOUT then
    fragment, fragmentAt = "", nil
  end

  local data, drained = readBounded()
  -- After a reset, a short read clears the old data. Use new data on the next run().
  if not data or (drainedAt and #data > 0 and not scanFrames(data, now)) then
    clearState()
  end
  if drained and candidate then
    local b3, b4, b5, b6, b7 = byte(candidate, 4, 8)
    roll = mixerAxis(floor(b3 / 16) + b4 * 16)
    pitch = mixerAxis(b5 + (b6 % 16) * 256)
    yaw = mixerAxis(floor(b6 / 16) + b7 * 16)
    -- Frames have no time stamp. If reading took several run() calls,
    -- count the 500 ms from the short read before those calls.
    positionAt, candidate = catchingUp and drainedAt or now, nil
  end

  -- EdgeTX can pause Lua during run(), so check the time again.
  local finishedAt = getTime()
  if finishedAt < now then
    clearState()
    return 0, 0, 0
  end
  if drainedAt and finishedAt - drainedAt >= TIMEOUT then
    clearState()
  end

  if drained then drainedAt = now end
  catchingUp = drainedAt ~= nil and not drained

  if positionAt and finishedAt - positionAt < TIMEOUT then
    return yaw, pitch, roll
  end
  positionAt = nil
  return 0, 0, 0
end

return {
  init = init,
  run = run,
  output = {"Yaw", "Pitch", "Roll"}
}
