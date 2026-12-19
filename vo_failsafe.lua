-- vo_failsafe.lua -- runs ON THE PIXHAWK (ArduPilot Lua scripting), companion of vo_fc.py --vo-to-fc nav.
--
-- Why (review 20261219b P0-3): vo_fc.py on the Jetson switches the navigation to the VO with GPS_PRIMARY 1
-- (GPS_AUTO_SWITCH 0). If the Jetson stops (crash, power, cable) or its "GPS_PRIMARY 0" never arrives, the
-- Pixhawk stays on GPS 2 = the VO with NO data: nothing on the Pixhawk switches back by itself (GPS_AUTO_SWITCH 0),
-- the EKF loses its position and the EKF failsafe lands the drone, even with a healthy GPS 1.
-- This script does that switch on the Pixhawk itself:
--   GPS_PRIMARY is 1 AND GPS 2 (VO) has no 3D fix or no message for GPS2_TIMEOUT_MS
--   AND GPS 1 has a 3D fix with >= MIN_SATS satellites   ->   GPS_PRIMARY 0 (GPS 1), message to the GCS.
-- It also reports the primary GPS the Pixhawk REALLY uses (gps:primary_sensor()) as NAMED_VALUE_FLOAT "GPSPRI"
-- (0 = GPS 1, 1 = GPS 2) every PERIOD_MS: vo_fc.py uses it to confirm a switch (not only the parameter).
-- Limits: it needs a usable GPS 1 (without one the EKF failsafe, FS_EKF_ACTION, is the only protection left);
-- it does not judge the VO itself (vo_fc.py does: step gate, drift vs GPS 1, timeouts -> it sends no fix, which
-- this script then sees as "GPS 2 no 3D fix").
-- Install: SCR_ENABLE 1 (reboot), copy to APM/scripts/ on the SD card, reboot. Needs a board with scripting
-- (2 MB flash: Pixhawk 2.4.8 / FMUv3 builds have it; 1 MB boards do not). Test: sitl_vo_fc.py --fc-lua.

local PERIOD_MS = 200
local GPS2_TIMEOUT_MS = 1500
local MIN_SATS = 6
local VO = 1                       -- GPS instance of the VO (GPS 2), 0-based

local said = false

local function age_ms(instance)
  local t = gps:last_message_time_ms(instance)
  if t == nil then return 1e9 end
  return (millis() - t):toint()
end

function update()
  gcs:send_named_float('GPSPRI', gps:primary_sensor())
  if param:get('GPS_PRIMARY') == 1 then
    local st2 = gps:status(VO) or 0
    local a2 = age_ms(VO)
    local st1 = gps:status(0) or 0
    local sats1 = gps:num_sats(0) or 0
    if (st2 < 3 or a2 > GPS2_TIMEOUT_MS) and st1 >= 3 and sats1 >= MIN_SATS then
      if param:set('GPS_PRIMARY', 0) then
        gcs:send_text(4, string.format('VOFS: GPS2 %s -> GPS_PRIMARY 0 (GPS1 %d sats)',
                                       a2 > GPS2_TIMEOUT_MS and 'timeout' or 'no fix', sats1))
      end
      said = false
    elseif (st2 < 3 or a2 > GPS2_TIMEOUT_MS) and not said then
      gcs:send_text(3, 'VOFS: GPS2 lost, GPS1 not usable: no switch (EKF failsafe)')
      said = true
    end
  else
    said = false
  end
  return update, PERIOD_MS
end

gcs:send_text(6, 'VOFS: vo_failsafe.lua running')
return update()
