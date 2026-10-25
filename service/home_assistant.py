#!/usr/bin/env python3
r"""Home Assistant: records the sensor node's readings and serves the page.

The ESP-NOW bus (espnow-service) is a short ring -- an hour, by design, because it is
a fan-out buffer and not an archive. Plotting a day needs a day, so this service keeps
its own copy: it follows the bus on its own cursor, extracts the readings from each
frame, and stores them for HISTORY_SECONDS.

That is exactly what the bus was built for. Reading consumes nothing, so this recorder
takes packets without competing with any other consumer, and its cursor is its own.

    espnow-service  --GET /packets?since=<cursor>-->  collector  -->  [24 h store]
                                                                          |
                                     browser  <--GET /history?hours=&--+

Bucketing happens HERE, not in the browser. A day at the node's 10 s cycle is 8640
readings; a chart has room for a few hundred points. Sending the day raw would mean a
megabyte per page load, so /history returns mean/min/max per bucket instead -- a few
kilobytes for the same picture.

Endpoints -- each also answers under /home-assistant, so the host port debugs exactly
like the nginx route:

    GET  /history[?hours=<h>][&bucket=<s>][&src=<mac>][&link_src=<mac>]
                                                          bucketed series  -> 200 JSON
    GET  /link[?window=<s>][&src=<mac>]                 link quality     -> 200 JSON
    GET  /dust/latest[?src=<mac>]                       newest dust, calibrated -> 200
    POST /tablet  {"level": 0-100, "charging": bool}    tablet battery   -> 200 JSON
    GET  /tablet                                        charger status   -> 200 JSON
    GET  /airly                                         outdoor PM, poll state -> 200
    GET  /forecast                                      Open-Meteo forecast -> 200 JSON
    GET  /smog                                          outdoor PM by the hour -> 200 JSON
    GET  /board                                         the couch tablet's board -> 200 JSON
    GET  /panel/                                        the couch tablet's page  -> 200 HTML
    POST /cleaner {"fan": "off|low|med|high"} and/or {"mute": bool} and/or {"auto": bool}
                  a fan speed given by hand turns auto off               -> 202 JSON
    GET  /cleaner                                       air cleaner state -> 200 JSON
    POST /fan {"power": 0-22, "swing": 0-120, "offset": -60-60}  fan settings -> 200 JSON
    GET  /fan                                           fan settings + report -> 200 JSON
    POST /fan/report  (the fan's ESP, once a second)    stores position -> 200 settings
    POST /fan/zero    the head's current position becomes the centre    -> 200 JSON
    GET  /health                                         counts and span -> 200 JSON
    GET  /                                               the page        -> 200 HTML

The page itself is served straight from the bind-mounted web directory, so editing it
needs no rebuild and no restart.

Readings are persisted as JSON Lines in HA_DATA_DIR so a restart does not blank the
chart. An unwritable directory is logged once and tolerated -- serving a live page with
no history beats refusing to serve.

Configuration: HA_UPSTREAM, HA_WEB_DIR, HA_DATA_DIR, HA_PORT, HA_PATH_PREFIX,
HA_SENSOR_MAC, HA_HISTORY_SECONDS, HA_MAX_READINGS, HA_POLL_WAIT_SECONDS,
HA_MAX_FILE_BYTES, HA_PERSIST, HA_BOOTSTRAP_FILE, HA_CHARGER_NODE, HA_CLEANER_NODE,
HA_DZIENNIK_URL, HA_CALENDAR_URL_FILE, HA_CALENDAR_BLACKLIST_FILE.
(The fan keeps its state in HA_DATA_DIR/fan.json, the cleaner its auto switch in
cleaner.json.)
"""

import bisect
import hashlib
import json
import math
import os
import sys
import threading
import time
import urllib.error
import urllib.parse
import urllib.request
from datetime import datetime, timedelta, timezone
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

import icalendar
import recurring_ical_events
from unidecode import unidecode

import auto_cleaner
import board

DEFAULT_UPSTREAM = "http://espnow-service:8080"
DEFAULT_WEB_DIR = "/web"
DEFAULT_DATA_DIR = "/data"
DEFAULT_PORT = 8080
DEFAULT_PATH_PREFIX = "/home-assistant"

# A day, which is what the chart is for. The count cap is the memory backstop, not the
# intended window: a day at the node's 10 s cycle is 8640 readings.
DEFAULT_HISTORY_SECONDS = 86400
DEFAULT_MAX_READINGS = 20000

# The bus long-polls, so the collector sleeps inside the request instead of spinning.
# Anything the bus receives arrives here within a round trip of being posted.
DEFAULT_POLL_WAIT_SECONDS = 25
# One page of the bus's cursor read. Its own cap is 5000; staying under it keeps a
# catch-up after an outage to a handful of modest responses.
UPSTREAM_PAGE_LIMIT = 2000
UPSTREAM_TIMEOUT_SECONDS = DEFAULT_POLL_WAIT_SECONDS + 10

# Backoff when the bus is unreachable. A recorder that hammers a service that is down
# only makes the restart slower, and nothing is lost by waiting -- the bus holds an
# hour, so a minute of downtime costs no readings at all.
RETRY_FIRST_SECONDS = 1.0
RETRY_MAX_SECONDS = 30.0
RETRY_GROWTH = 2.0

DEFAULT_MAX_FILE_BYTES = 32 * 1024 * 1024
COMPACT_MARGIN = 1.2

# What a chart can actually show. Both bound the answer regardless of what is asked
# for, so a hand-written query cannot ask for a day at one-second resolution.
DEFAULT_BUCKET_TARGET_POINTS = 360
MIN_BUCKET_SECONDS = 1
MAX_BUCKET_POINTS = 4000
MAX_HISTORY_HOURS = 168

# DS18B20 sentinels. -127 is the disconnected reading; a frame that carries it is not a
# measurement and must never reach a chart.
DISCONNECTED_CELSIUS = -127.0
IMPLAUSIBLE_BELOW_C = -60.0
IMPLAUSIBLE_ABOVE_C = 130.0

# Li-ion, with margin over the 4.2 V full charge. Outside this the divider is floating
# or unwired, not a battery.
BATTERY_MIN_VOLTS = 2.0
BATTERY_MAX_VOLTS = 4.6

# Relative humidity, carried as "h" on a sensor entry (the node's AHT2x). The sensor itself
# clamps to this range, so anything outside is a corrupt frame, not air.
HUMIDITY_MIN_PERCENT = 0.0
HUMIDITY_MAX_PERCENT = 100.0
DECIMALS_HUMIDITY = 1

# Magnus approximation of saturation vapour pressure over water (Sonntag 1990 constants),
# within 0.1 % from -45 to 60 C. Absolute humidity is derived from it at
# serve time, from the temperature and RH the same sensor measured in the same frame --
# never from another probe, which would be different air.
MAGNUS_HPA = 6.112
MAGNUS_A = 17.62
MAGNUS_B_C = 243.12
# Absolute humidity in g/m3 from vapour pressure in hPa: 100 * M_water / R = 216.7 g*K/(m3*hPa).
VAPOUR_G_K_PER_M3_HPA = 216.7
KELVIN_OFFSET = 273.15
DECIMALS_ABSOLUTE_HUMIDITY = 2

# Copies of one reading never outnumber the retry ladder, so a short lookback is enough to
# recognise a retransmission of something already stored without ever matching a sequence
# number reused after a node restart.
MAX_DUPLICATE_LOOKBACK = 24
DEFAULT_LINK_WINDOW_SECONDS = 300
# The combined quality score -> bars, so the indicator moves for either failure mode: a link
# that delivers everything but retries five times reads as badly as one losing four readings
# in five, because it is costing the same and telling you the same thing.
LINK_QUALITY_BANDS = (
    (0.95, 4, "excellent"),
    (0.80, 3, "good"),
    (0.50, 2, "fair"),
    (0.20, 1, "poor"),
    (0.0, 0, "bad"),
)
LINK_QUALITY_UNKNOWN = "unknown"
LINK_QUALITY_OFFLINE = "offline"
FIRST_ATTEMPT = 1
RATIO_DECIMALS = 3
# A node silent for longer than this many of its own frame intervals is offline. Below it,
# each interval that passed without a frame already counts as a missed one.
LINK_OFFLINE_PERIODS = 3
# One interval of slack before silence counts as loss, so a frame merely due is not missed.
LINK_SILENCE_GRACE_PERIODS = 1.5
PERCENT = 100.0

# Plantower PMS: rated 0-500 ug/m3 effective, 999 reported maximum. Anything outside is
# not a reading.
PM_MAX_UG = 1000
PM_CHANNELS = ("pm1", "pm25", "pm10")
DECIMALS_DUST = 1
# Server-side correction, in ug/m3, on top of whatever the node already applied (it sends
# raw minus 6 on every channel). Applied when data is SERVED, not when it is stored: the
# stored history stays exactly as the node sent it, so the whole chart is corrected the same
# way and changing these needs a restart rather than a rewrite of the day's readings.
PM_OFFSET_UG = {"pm1": 0.0, "pm25": -2.0, "pm10": -5.0}

# --- tablet charger ----------------------------------------------------------------------
# The kiosk tablet reports its own battery; the charger is switched through a GPIO on the
# dust node, so the battery stays between these two levels instead of sitting at 100%,
# which is what shortens a Li-ion's life on a device that is plugged in all day.
DEFAULT_CHARGER_NODE = "84:f3:eb:da:f4:8e"
CHARGE_START_PERCENT = 50            # at or below: charger on
CHARGE_STOP_PERCENT = 70             # at or above: charger off; between the two: no change
# No report for this long and the controller stops trusting the last level and switches
# the charger on. Charging to 100% is harmless; a tablet that dies because a report went
# missing is not. The node has its own, longer failsafe for when this service is down.
TABLET_STALE_SECONDS = 15 * 60
# How often the current decision is re-sent even when nothing changed. The node releases the
# pin (charging) if an "off" is not refreshed within 30 min, so this has to be well inside it.
CHARGER_REFRESH_SECONDS = 5 * 60
# A command still undelivered after this is stale; a newer one will follow.
CHARGER_COMMAND_TTL_SECONDS = 120
CHARGER_ON = "on"
CHARGER_OFF = "off"
MAX_POST_BYTES = 4096
PERCENT_SCALE = 100.0
# Tablet reports are stored as readings under this source name rather than a MAC.
TABLET_SOURCE = "tablet"

# Airly, the public outdoor air-quality network. Its readings are stored as their own
# source with their own key ("apm"), never merged into "pm": the PMS indoors is corrected
# server-side and Airly is not, and one line averaging indoor with outdoor air would
# describe neither.
AIRLY_SOURCE = "airly"
AIRLY_API = "https://airapi.airly.eu/v2/measurements"
# The free key allows about a hundred requests a day and Airly itself only refreshes
# about hourly, so every 15 minutes is 96 a day, fresh enough, and inside the quota.
AIRLY_POLL_SECONDS = 15 * 60
AIRLY_RETRY_SECONDS = 60
AIRLY_TIMEOUT_SECONDS = 20
AIRLY_CHANNELS = {"PM1": "pm1", "PM25": "pm25", "PM10": "pm10"}
AIRLY_CAQI_INDEX = "AIRLY_CAQI"
DEFAULT_AIRLY_KEY_FILE = "/run/secrets/airly_api_key"

# Weather forecast from Open-Meteo: free, no key, and it blends ECMWF, ICON and GFS for the
# location. Its models run a few times a day, so half-hourly is more than fresh enough at
# about 50 of the 10,000 calls a day it allows.
FORECAST_API = "https://api.open-meteo.com/v1/forecast"
FORECAST_POLL_SECONDS = 30 * 60
FORECAST_RETRY_SECONDS = 2 * 60
FORECAST_TIMEOUT_SECONDS = 20
# A day back as well as two ahead: the page draws the model's line under the measured one
# for the whole day chart, which is how far off the forecast runs becomes visible.
FORECAST_PAST_DAYS = 1
FORECAST_DAYS = 2
FORECAST_HOURLY = ("temperature_2m", "apparent_temperature", "precipitation_probability",
                   "precipitation", "weather_code", "wind_speed_10m", "wind_gusts_10m",
                   "cloud_cover")
FORECAST_DAILY = ("temperature_2m_max", "temperature_2m_min", "precipitation_sum",
                  "precipitation_probability_max", "weather_code", "sunrise", "sunset")
FORECAST_FILENAME = "forecast.json"
# Open-Meteo's air-quality model (CAMS): pollen, and PM where Airly's own 24 h forecast ends
# or Airly is down. Hourly is as often as the model changes.
AIR_QUALITY_API = "https://air-quality-api.open-meteo.com/v1/air-quality"
AIR_QUALITY_POLL_SECONDS = 60 * 60
AIR_QUALITY_DAYS = 2
AIR_QUALITY_HOURLY = ("pm10", "pm2_5", "alder_pollen", "birch_pollen", "grass_pollen",
                      "mugwort_pollen", "ragweed_pollen")
AIR_QUALITY_FILENAME = "air_quality.json"
# An Airly reading older than this no longer stands for the air now; the model does instead.
AIRLY_CURRENT_MAX_AGE_SECONDS = 2 * 60 * 60

# --- couch board ---------------------------------------------------------------------------
# The school diary (dziennik-service), reached over the compose network.
DEFAULT_DZIENNIK_URL = "http://dziennik-service:8080"
DZIENNIK_SCHEDULE_PATH = "/api/data/SCHEDULE"
# The timetable tells the hours of lesson numbers, so a test in lesson 2 starts at 8:55.
DZIENNIK_TIMETABLE_PATH = "/api/data/TIMETABLE"
DZIENNIK_POLL_SECONDS = 15 * 60
DZIENNIK_RETRY_SECONDS = 2 * 60
DZIENNIK_TIMEOUT_SECONDS = 20
# The personal Google Calendar, through its secret iCal address, kept in a Docker secret
# because the address alone grants read access to the whole calendar.
DEFAULT_CALENDAR_URL_FILE = "/run/secrets/google_calendar_ics"
DEFAULT_CALENDAR_BLACKLIST_FILE = "/run/secrets/calendar_blacklist"
CALENDAR_FILE_HASH_CHARS = 12
CALENDAR_POLL_SECONDS = 15 * 60
CALENDAR_RETRY_SECONDS = 2 * 60
CALENDAR_TIMEOUT_SECONDS = 30
# Events are expanded from yesterday (one still running) through the board's week ahead.
CALENDAR_DAYS_AHEAD = board.WEEK_AHEAD_DAYS + 1
# Which sensors the board reads. The living room's AHT10 and PMS sit on the dust node; the
# outdoor DS18B20 on the sensor node.
OUTSIDE_SENSOR_ID = "1A539D"
LIVING_SENSOR_ID = "AHT10"
LIVING_DUST_NODE = "84:f3:eb:da:f4:8e"
# The last minute of readings, as the main page averages them.
BOARD_AVERAGE_SAMPLES = 5
# Older than this a sensor reads as unknown rather than as the temperature now.
BOARD_SENSOR_MAX_AGE_SECONDS = 15 * 60
CHARGER_TICK_SECONDS = 30
# How long after a send the node's frames may still show the old pin state before that
# counts as a disagreement: relay (~2 s) plus a node cycle (10 s), with margin.
CHARGER_CONFIRM_SECONDS = 20

# --- air cleaner -------------------------------------------------------------------------
# The ESP32-C3 wired in parallel with the cleaner's own board. Unlike the charger, the node is
# the authority on its state: it may refuse a speed (the panel is running one) or drop it (the
# panel took over), so nothing here re-asserts a decision on a timer. A command is re-sent
# only until a frame echoes its id, then left alone.
DEFAULT_CLEANER_NODE = "90:da:72:87:58:80"
CLEANER_FAN_LEVELS = ("off", "low", "med", "high")
# The gateway polls every 2 s and the node answers a command with a frame at once, so an
# echo normally arrives in 3-5 s. Re-sent at this interval until it does.
CLEANER_RESEND_SECONDS = 6
# Given up after this; the page shows the command as undelivered.
CLEANER_COMMAND_GIVE_UP_SECONDS = 45
CLEANER_COMMAND_TTL_SECONDS = 10
CLEANER_TICK_SECONDS = 1
# The node sends a heartbeat every 10 s; three missed is offline.
CLEANER_STALE_SECONDS = 35
# Auto mode sets the speed from the living room's PM2.5 (auto_cleaner.py), checked this often.
CLEANER_AUTO_SECONDS = 30
CLEANER_STATE_FILENAME = "cleaner.json"
CLEANER_AUTO_DEFAULT = True
MILLISECONDS = 1000

# --- oscillating fan -----------------------------------------------------------------------
# An ESP32-C3 on WiFi drives the fan's oscillation stepper itself and its speed over the fan
# board's UART. It has no position sensor, so it counts steps from a calibrated centre and
# posts the count here once a second; after a power cut it fetches the count back and carries
# on. The offset is where the sweep is centred, -60..60 with 0 at the mechanical centre: the
# travel the fan's own 120 deg setting covers. The ESP's position is in half-steps from it.
FAN_STATE_FILENAME = "fan.json"
FAN_POWER_MAX = 22
FAN_TRAVEL_DEGREES = 120
FAN_OFFSET_LIMIT = FAN_TRAVEL_DEGREES // 2
FAN_HALF_STEPS_PER_DEGREE = 38.4
FAN_DEFAULT_SETTINGS = {"power": 0, "swing": 30, "offset": 0}
# The ESP reports every second; a few missed is offline.
FAN_STALE_SECONDS = 5
# Reported while the fan's own panel is on; the page is read-only then.
FAN_PANEL_MODES = ("panel", "parking")

JSON_CONTENT_TYPE = "application/json; charset=utf-8"
STATIC_CONTENT_TYPES = {
    ".html": "text/html; charset=utf-8",
    ".css": "text/css; charset=utf-8",
    ".js": "application/javascript; charset=utf-8",
    ".json": JSON_CONTENT_TYPE,
    ".svg": "image/svg+xml",
    ".png": "image/png",
    ".ico": "image/x-icon",
}
DEFAULT_CONTENT_TYPE = "application/octet-stream"
INDEX_FILENAME = "index.html"

HEALTH_PATHS = ("/health", "/healthz")
DECIMALS_CELSIUS = 3
DECIMALS_VOLTS = 3
SECONDS_PER_HOUR = 3600.0


def utc_timestamp():
    return datetime.now(timezone.utc).strftime("%Y-%m-%dT%H:%M:%S.%f")[:-3] + "Z"


def log(message):
    sys.stderr.write("%s %s\n" % (utc_timestamp(), message))


def env_int(name, default):
    raw = os.environ.get(name)
    return int(raw) if raw else default


def env_text(name, default):
    raw = os.environ.get(name)
    return raw if raw else default


def env_flag(name, default):
    raw = os.environ.get(name)
    return raw not in ("0", "false", "no") if raw else default


def rounded(value, decimals):
    return None if value is None else round(value, decimals)


def delivery_walk(readings):
    """Expected vs received readings, from the gaps in `seq`.

    A reading the radio never got through does not exist here -- no copy of it arrived, so
    there is nothing to store. The only trace it leaves is a hole in the sequence numbers,
    because the node increments `seq` whether a reading was delivered or abandoned.

    The step between consecutive readings is what the node produced in between: a step of 1
    means nothing was missed, a step of 4 means three readings were lost outright. A step of
    zero or less is a counter reset, never loss -- the node rebooted, and treating that as
    thousands of missing readings is the classic way this metric goes wrong.

    Yields (reading, expected_step) so a caller can attribute the loss to whichever bucket
    noticed it.
    """
    previous = None
    for reading in readings:
        sequence = reading.get("seq")
        if sequence is None or previous is None:
            step = 1
        else:
            step = sequence - previous
            if step <= 0:
                step = 1
        if sequence is not None:
            previous = sequence
        yield reading, step


def per_source_walk(readings):
    """delivery_walk, run separately for each node.

    Sequence numbers are per node. Walked together, two nodes' counters interleave and
    every step between them reads as a reset or a gap -- so the temperature node's link
    quality would be scored against the dust node's numbering. Grouped first, each walk
    sees only its own node's sequence.
    """
    by_source = {}
    for reading in readings:
        by_source.setdefault(reading.get("src"), []).append(reading)
    for group in by_source.values():
        yield from delivery_walk(group)


def calibrate_pm(channel, value):
    """One PM channel with the server-side offset applied, floored at zero.

    A negative concentration is the offset overshooting clean air, not a measurement.
    """
    return max(0.0, value + PM_OFFSET_UG.get(channel, 0.0))


def dust_in(payload):
    """{"pm1", "pm25", "pm10"} in ug/m3 from a dust frame's "pm" list, or None."""
    if not isinstance(payload, dict):
        return None
    values = payload.get("pm")
    if not isinstance(values, list) or len(values) != len(PM_CHANNELS):
        return None
    if not all(isinstance(value, (int, float)) and 0 <= value <= PM_MAX_UG for value in values):
        return None
    return {name: float(value) for name, value in zip(PM_CHANNELS, values)}


def quality_score(received, expected, attempts):
    """One number, 0..1, combining whether readings arrived and what they cost.

        quality = delivery x efficiency
                = (received / expected) x (received / attempts)
                = received^2 / (expected x attempts)

    The two factors are independent and both belong:

      delivery    share of readings that arrived at all. A reading lost outright is worth
                  nothing no matter how cheaply the others were sent.
      efficiency  share of transmissions that accomplished something. One send per reading
                  is perfect; two means half the airtime bought nothing. This is literally
                  the fraction of the radio's work that was not wasted.

    So the anchors come out as asked, and nothing needs a tuning constant:

        delivered, first attempt        1.0 x 1.0    = 1.00  -> 100
        nothing delivered               0.0 x  -     = 0.00  ->   0
        all delivered, 2 sends each     1.0 x 0.50   = 0.50  ->  50
        all delivered, 5 sends each     1.0 x 0.20   = 0.20  ->  20
        half delivered, 1 send each     0.5 x 1.0    = 0.50  ->  50
        half delivered, 5 sends each    0.5 x 0.20   = 0.10  ->  10

    Both degradations are visible and they compound, which is right: a link that loses half
    its readings AND retries five times on the rest is worse than either fault alone.
    """
    if expected <= 0 or attempts <= 0 or received <= 0:
        return 0.0
    return max(0.0, min(1.0, (received * received) / float(expected * attempts)))


def quality_band(rate):
    """Share of first-attempt successes -> (bars, label). First band met wins."""
    for threshold, bars, label in LINK_QUALITY_BANDS:
        if rate >= threshold:
            return bars, label
    return 0, LINK_QUALITY_BANDS[-1][2]


def frame_period(records):
    """A node's interval between frames: the median spacing per sequence step."""
    spacings = []
    ordered = sorted(records, key=lambda record: record["ts"])
    for earlier, later in zip(ordered, ordered[1:]):
        step = (later.get("seq") or 0) - (earlier.get("seq") or 0)
        if step > 0 and later["ts"] > earlier["ts"]:
            spacings.append((later["ts"] - earlier["ts"]) / step)
    if not spacings:
        return None
    spacings.sort()
    return spacings[len(spacings) // 2]


def silent_frames(selected, now):
    """Frames each node should have sent since its last one arrived, and whether it is off.

    Sequence gaps only reveal loss once a later frame arrives, so a node that went quiet
    would keep its last score until its frames aged out of the window. Silence is loss
    too: every interval past the last frame counts as a frame that never made it.
    """
    by_source = {}
    for record in selected:
        by_source.setdefault(record.get("src"), []).append(record)
    missing = 0
    offline = False
    silent_seconds = 0.0
    for records in by_source.values():
        period = frame_period(records)
        silence = now - max(record["ts"] for record in records)
        silent_seconds = max(silent_seconds, silence)
        if period is None:
            continue
        missing += max(0, int(silence / period - LINK_SILENCE_GRACE_PERIODS) + 1) \
            if silence > LINK_SILENCE_GRACE_PERIODS * period else 0
        offline = offline or silence > LINK_OFFLINE_PERIODS * period
    return missing, offline, silent_seconds


def summarise_link(selected, window_seconds):
    """Link quality from records carrying seq, a_last and copies -- see link_quality."""
    if not selected:
        return {"window_seconds": window_seconds, "readings": 0, "bars": None,
                "quality": LINK_QUALITY_UNKNOWN}
    silent_missing, offline, silent_seconds = silent_frames(selected, time.time())
    readings = len(selected)
    attempts = sum(reading["a_last"] for reading in selected)
    arrived = sum(reading.get("copies", 1) for reading in selected)
    clean = sum(1 for reading in selected if reading["a_last"] == FIRST_ATTEMPT)
    # Readings the node produced, including the ones no copy of which ever arrived.
    expected = sum(step for _, step in per_source_walk(selected)) + silent_missing
    missed = max(0, expected - readings)
    # Sent and never seen here.
    outbound_lost = max(0, attempts - arrived)
    # Arrived, but did not stop the node retrying, so their acknowledgement was lost.
    unacknowledged = max(0, arrived - readings)
    clean_rate = clean / readings
    score = quality_score(readings, expected, attempts)
    bars, quality = quality_band(score)
    if offline:
        bars, quality = 0, LINK_QUALITY_OFFLINE
    return {
        "window_seconds": window_seconds,
        "offline": offline,
        "silent_seconds": round(silent_seconds, 1),
        "readings": readings,
        "expected": expected,
        "missed": missed,
        "delivery_rate": round(readings / expected, RATIO_DECIMALS) if expected else 0.0,
        "efficiency": round(readings / attempts, RATIO_DECIMALS) if attempts else 0.0,
        "quality_score": round(score, RATIO_DECIMALS),
        "quality_percent": round(score * PERCENT, 1),
        "attempts": attempts,
        "arrived": arrived,
        "first_try": clean,
        "first_try_rate": round(clean_rate, RATIO_DECIMALS),
        "attempts_per_reading": round(attempts / readings, RATIO_DECIMALS),
        "copies_per_reading": round(arrived / readings, RATIO_DECIMALS),
        "outbound_lost": outbound_lost,
        "outbound_loss_rate": round(outbound_lost / attempts, RATIO_DECIMALS),
        "unacknowledged": unacknowledged,
        "ack_loss_rate": round(unacknowledged / arrived, RATIO_DECIMALS),
        "bars": bars,
        "quality": quality,
    }


def readings_in(payload):
    """The per-sensor readings in one frame, or [] if it carries none.

    Frames look like {"seq":N,"v":3.79,"s":[{"id":"1A539D","t":22.4,"raw":22.7}]}.
    Older builds sent a single bare {"t":..} with no list, and the bus may still hold
    both shapes for a while after a reflash, so that form is still accepted.
    """
    if not isinstance(payload, dict):
        return []
    sensors = payload.get("s")
    if isinstance(sensors, list):
        return [entry for entry in sensors if isinstance(entry, dict)]
    if isinstance(payload.get("t"), (int, float)):
        return [{"id": payload.get("id"), "t": payload.get("t"),
                 "raw": payload.get("raw")}]
    return []


def plausible_celsius(value):
    """DS18B20 readings that are real measurements rather than sentinels.

    -127 is the library's disconnected value and 0.00 shows up when a scratchpad read
    fails, but 0 is also a real temperature, so only the impossible range is rejected
    here -- a sensor that is genuinely at freezing must still plot.
    """
    if not isinstance(value, (int, float)):
        return False
    if value == DISCONNECTED_CELSIUS:
        return False
    return IMPLAUSIBLE_BELOW_C <= value <= IMPLAUSIBLE_ABOVE_C


def plausible_humidity(value):
    if not isinstance(value, (int, float)):
        return False
    return HUMIDITY_MIN_PERCENT <= value <= HUMIDITY_MAX_PERCENT


def saturation_hpa(celsius):
    return MAGNUS_HPA * math.exp(MAGNUS_A * celsius / (MAGNUS_B_C + celsius))


def absolute_humidity_g_m3(celsius, humidity_percent):
    vapour_hpa = humidity_percent / HUMIDITY_MAX_PERCENT * saturation_hpa(celsius)
    return VAPOUR_G_K_PER_M3_HPA * vapour_hpa / (KELVIN_OFFSET + celsius)


def plausible_volts(value):
    if not isinstance(value, (int, float)):
        return False
    return BATTERY_MIN_VOLTS <= value <= BATTERY_MAX_VOLTS


def reading_from_packet(packet):
    """One stored reading from one bus packet, or None if it carries no measurement.

    Storing the extracted shape rather than the raw packet is deliberate: the chart
    needs temperatures over time and nothing else, and it keeps a day of history to a
    few hundred kilobytes on disk.
    """
    if not isinstance(packet, dict):
        return None
    timestamp = packet.get("ts")
    if not isinstance(timestamp, (int, float)):
        return None
    payload = packet.get("json")
    temperatures = {}
    humidity = {}
    for sensor in readings_in(payload):
        identifier = sensor.get("id")
        if not isinstance(identifier, str):
            continue
        if plausible_humidity(sensor.get("h")):
            humidity[identifier] = float(sensor["h"])
        if plausible_celsius(sensor.get("t")):
            temperatures[identifier] = float(sensor["t"])
    volts = payload.get("v") if isinstance(payload, dict) else None
    volts = float(volts) if plausible_volts(volts) else None
    dust = dust_in(payload)
    # "chg": 1 when the dust node is holding the charger pin HIGH (cut off), 0 when floating.
    charger_cut = payload.get("chg") if isinstance(payload, dict) else None
    if charger_cut not in (0, 1):
        charger_cut = None
    if (not temperatures and not humidity and volts is None and dust is None
            and charger_cut is None):
        return None
    reading = {"ts": float(timestamp), "t": temperatures, "copies": 1}
    if humidity:
        reading["h"] = humidity
    if dust is not None:
        reading["pm"] = dust
    if charger_cut is not None:
        reading["chg"] = charger_cut
    if isinstance(payload, dict):
        if isinstance(payload.get("seq"), int):
            reading["seq"] = payload["seq"]
        # Which transmission of this reading the frame is. Both ends start equal and drift
        # apart as copies arrive: a_first is the earliest attempt that reached the gateway,
        # a_last the latest, so together with `copies` they separate the two failure modes.
        attempt = payload.get("a")
        if isinstance(attempt, int) and attempt >= FIRST_ATTEMPT:
            reading["a_first"] = attempt
            reading["a_last"] = attempt
    if isinstance(packet.get("id"), int):
        # The bus id is kept so a restart resumes the cursor exactly where it stopped,
        # with no separate cursor file to fall out of step with the readings.
        reading["id"] = packet["id"]
    if volts is not None:
        reading["v"] = volts
    source = packet.get("src")
    if isinstance(source, str):
        reading["src"] = source
    return reading


class Persistence:
    """Append-only JSON Lines, so a restart does not blank the chart.

    Modelled on the bus's own persistence. An unwritable directory is logged once and
    then tolerated: a live page with no history is far better than refusing to serve.
    """

    def __init__(self, path, max_file_bytes, enabled):
        self.path = path
        self.max_file_bytes = max_file_bytes
        self.enabled = enabled
        self.lock = threading.Lock()
        self.complained = False

    def _complain(self, error):
        if not self.complained:
            log("cannot persist %s: %s (continuing in memory)" % (self.path, error))
            self.complained = True

    def load(self):
        """Every stored reading, oldest first, later records winning per id.

        Keyed by id rather than read straight through, because a reading is appended again
        each time a retransmission of it is merged in: the last record for an id is the
        complete one. Readings with no id -- there should be none -- are kept as they come.
        """
        if not self.enabled:
            return []
        keyed = {}
        unkeyed = []
        try:
            with open(self.path) as handle:
                for line in handle:
                    line = line.strip()
                    if not line:
                        continue
                    try:
                        reading = json.loads(line)
                    except ValueError:
                        continue
                    if not isinstance(reading, dict) or not isinstance(
                            reading.get("ts"), (int, float)):
                        continue
                    if isinstance(reading.get("id"), int):
                        keyed[reading["id"]] = reading
                    else:
                        unkeyed.append(reading)
        except FileNotFoundError:
            return []
        except OSError as error:
            self._complain(error)
            return []
        readings = list(keyed.values()) + unkeyed
        readings.sort(key=lambda reading: reading["ts"])
        return readings

    def append(self, reading):
        if not self.enabled:
            return
        try:
            with self.lock:
                with open(self.path, "a") as handle:
                    handle.write(json.dumps(reading) + "\n")
        except OSError as error:
            self._complain(error)

    def oversized(self):
        if not self.enabled:
            return False
        try:
            return os.path.getsize(self.path) > self.max_file_bytes
        except OSError:
            return False

    def compact(self, readings):
        """Rewrites the file as exactly what is still retained."""
        if not self.enabled:
            return
        temporary = self.path + ".tmp"
        try:
            with self.lock:
                with open(temporary, "w") as handle:
                    for reading in readings:
                        handle.write(json.dumps(reading) + "\n")
                os.replace(temporary, self.path)
            log("compacted %s to %d readings" % (self.path, len(readings)))
        except OSError as error:
            self._complain(error)


class ReadingStore:
    """A day of per-sensor readings, trimmed by age and by count.

    Bucketing lives here rather than in the browser. A day at the node's 10 s cycle is
    8640 readings and a chart has room for a few hundred points, so answering with
    mean/min/max per bucket turns a megabyte into a few kilobytes without losing the
    shape -- or the spikes, which is why min and max travel with the mean.
    """

    def __init__(self, history_seconds, max_readings, persistence):
        self.history_seconds = history_seconds
        self.max_readings = max_readings
        self.persistence = persistence
        self.lock = threading.Lock()
        self.readings = []
        self.total_recorded = 0

    def load(self):
        stored = self.persistence.load()
        with self.lock:
            self.readings = stored
            self._trim(time.time())
        log("loaded %d readings spanning %s" % (len(stored), self.describe_span()))

    def _trim(self, now):
        horizon = now - self.history_seconds
        first_kept = 0
        while (first_kept < len(self.readings)
               and self.readings[first_kept]["ts"] < horizon):
            first_kept += 1
        if first_kept:
            self.readings = self.readings[first_kept:]
        excess = len(self.readings) - self.max_readings
        if excess > 0:
            self.readings = self.readings[excess:]

    def _merge_copy(self, reading):
        """Folds a retransmission into the reading already stored, or returns None.

        The gateway relays every copy it receives, so one reading can arrive five times.
        Storing them separately would triple-count the chart's samples and make the
        delivery ratio read better the worse the link got. Merging keeps one reading and
        records what the copies say about the link instead.
        """
        sequence = reading.get("seq")
        if sequence is None:
            return None
        source = reading.get("src")
        for existing in reversed(self.readings[-MAX_DUPLICATE_LOOKBACK:]):
            if existing.get("seq") != sequence or existing.get("src") != source:
                continue
            existing["copies"] = existing.get("copies", 1) + 1
            attempt = reading.get("a_last")
            if attempt is not None:
                existing["a_first"] = min(existing.get("a_first", attempt), attempt)
                existing["a_last"] = max(existing.get("a_last", attempt), attempt)
            newest = reading.get("id")
            if isinstance(newest, int):
                # The cursor has to follow the newest packet ingested, but the stored id
                # stays the first copy's so the persisted record keeps one stable key.
                existing["last_packet_id"] = max(
                    existing.get("last_packet_id", existing.get("id", 0)), newest)
            return existing
        return None

    def append(self, reading):
        with self.lock:
            merged = self._merge_copy(reading)
            stored = merged if merged is not None else reading
            if merged is None:
                self.readings.append(reading)
                self.total_recorded += 1
            self._trim(time.time())
        # A later record for the same id supersedes the earlier one on load, which is how a
        # merge becomes durable without ever rewriting the file in place.
        self.persistence.append(stored)

    def add_in_order(self, reading):
        """Inserts a reading at its place in time; for sources that report history late."""
        with self.lock:
            stamps = [existing["ts"] for existing in self.readings]
            self.readings.insert(bisect.bisect_right(stamps, reading["ts"]), reading)
            self.total_recorded += 1
            self._trim(time.time())
        self.persistence.append(reading)

    def latest_ts(self, source):
        with self.lock:
            for reading in reversed(self.readings):
                if reading.get("src") == source:
                    return reading["ts"]
        return None

    def maybe_compact(self):
        if not self.persistence.oversized():
            return
        with self.lock:
            retained = list(self.readings)
        self.persistence.compact(retained)

    def last_id(self):
        """The newest bus id recorded, so the collector resumes from it.

        Takes the highest of the first copy's id and the newest copy merged into it --
        otherwise a merged reading would report an id older than packets already seen and
        the collector would re-read every duplicate on restart.
        """
        newest = 0
        with self.lock:
            for reading in self.readings:
                for key in ("id", "last_packet_id"):
                    value = reading.get(key)
                    if isinstance(value, int):
                        newest = max(newest, value)
        return newest

    def describe_span(self):
        with self.lock:
            if not self.readings:
                return "nothing"
            span = self.readings[-1]["ts"] - self.readings[0]["ts"]
        return "%.1f h" % (span / SECONDS_PER_HOUR)

    def stats(self):
        with self.lock:
            oldest = self.readings[0]["ts"] if self.readings else None
            newest = self.readings[-1]["ts"] if self.readings else None
            sensors = sorted({identifier for reading in self.readings
                              for identifier in reading.get("t", {})})
            return {
                "readings": len(self.readings),
                "recorded_total": self.total_recorded,
                "oldest_ts": oldest,
                "newest_ts": newest,
                "span_seconds": rounded(newest - oldest, 1) if oldest else 0,
                "sensors": sensors,
                "history_seconds": self.history_seconds,
                "max_readings": self.max_readings,
            }

    def link_quality(self, window_seconds, source=None):
        """Radio link quality from what the attempt numbers say, not from sequence gaps.

        Each reading carries the attempt it was transmitted on, and the gateway relays every
        copy, so three counts per reading separate the two failure modes:

            attempts  a_last  -- how many transmissions the node made, as far as we saw
            arrived   copies  -- how many of them actually reached the gateway
            the rest          -- attempts that were sent and never seen

        A reading that arrives once with a=1 was delivered and acknowledged first time. A
        reading that arrives five times as a=1..5 was delivered first time and the node
        retried anyway, because the acknowledgement never came back -- the data was never
        the problem. A reading that first appears as a=4 lost three attempts on the way out.
        Both look identical in a sequence-gap ratio, which is why that metric could not tell
        them apart, and why duplicates made it read BETTER as the link got worse.
        """
        now = time.time()
        start = now - window_seconds
        with self.lock:
            selected = [reading for reading in self.readings
                        if reading["ts"] >= start
                        and "a_last" in reading
                        and (source is None or reading.get("src") == source)]
        return summarise_link(selected, window_seconds)

    def add_tablet(self, level_percent, charging):
        """One battery report from the kiosk tablet, kept alongside the node readings."""
        reading = {"ts": time.time(), "t": {}, "src": TABLET_SOURCE, "copies": 1,
                   "tb": round(level_percent / PERCENT_SCALE, RATIO_DECIMALS)}
        if charging is not None:
            reading["tc"] = bool(charging)
        self.append(reading)

    def latest_tablet(self):
        """(ts, level percent, charging or None) of the newest tablet report, or None."""
        with self.lock:
            for reading in reversed(self.readings):
                if reading.get("src") == TABLET_SOURCE and "tb" in reading:
                    return reading["ts"], reading["tb"] * PERCENT_SCALE, reading.get("tc")
        return None

    def latest_charger_pin(self, node):
        """(ts, 1 if the node reports the pin HIGH/cut, 0 if floating) or None."""
        with self.lock:
            for reading in reversed(self.readings):
                if reading.get("src") == node and "chg" in reading:
                    return reading["ts"], reading["chg"]
        return None

    def recent_mean(self, field, name, source=None, samples=BOARD_AVERAGE_SAMPLES,
                    max_age_seconds=BOARD_SENSOR_MAX_AGE_SECONDS):
        """Mean of the newest `samples` values of reading[field][name], or None if stale."""
        horizon = time.time() - max_age_seconds
        values = []
        with self.lock:
            for reading in reversed(self.readings):
                if reading["ts"] < horizon or len(values) >= samples:
                    break
                if source is not None and reading.get("src") != source:
                    continue
                value = (reading.get(field) or {}).get(name)
                if isinstance(value, (int, float)):
                    values.append(value)
        return sum(values) / len(values) if values else None

    def latest_dust(self, source=None):
        """The newest dust reading, calibrated, or None if there is none yet."""
        with self.lock:
            for reading in reversed(self.readings):
                if "pm" in reading and (source is None or reading.get("src") == source):
                    return {
                        "ts": reading["ts"],
                        "src": reading.get("src"),
                        "pm": {channel: round(calibrate_pm(channel, value), DECIMALS_DUST)
                               for channel, value in reading["pm"].items()},
                        "offsets": PM_OFFSET_UG,
                    }
        return None

    def series(self, window_seconds, bucket_seconds, source=None, link_source=None):
        """Bucketed mean/min/max per sensor, plus battery, over the last window.

        A bucket with no readings is simply absent rather than being emitted empty, so
        an outage arrives at the page as a hole in the data. The page draws that as a
        break in the line: an outage should look like an outage, not like a straight
        line drawn across it.
        """
        now = time.time()
        start = now - window_seconds
        with self.lock:
            selected = [reading for reading in self.readings
                        if reading["ts"] >= start
                        and (source is None or reading.get("src") == source)]
        sensors = {}
        humidity = {}
        absolute_humidity = {}
        battery = {}
        dust = {}
        outdoor_dust = {}
        tablet = {}
        link = {}
        # Walked in order, per node, so a sequence gap is attributed to the bucket that
        # noticed it. The link curve describes one node -- link_source -- because a single
        # score over two radios in different places would describe neither.
        for reading, expected_step in per_source_walk(selected):
            slot = int(reading["ts"] // bucket_seconds) * bucket_seconds
            if "a_last" in reading and (link_source is None
                                        or reading.get("src") == link_source):
                self._accumulate_link(link, slot, reading, expected_step)
            if "tb" in reading:
                self._accumulate(tablet, slot, reading["tb"])
            for channel, value in reading.get("apm", {}).items():
                self._accumulate(outdoor_dust.setdefault(channel, {}), slot, value)
            for channel, value in reading.get("pm", {}).items():
                self._accumulate(dust.setdefault(channel, {}), slot,
                                 calibrate_pm(channel, value))
            for identifier, celsius in reading.get("t", {}).items():
                self._accumulate(sensors.setdefault(identifier, {}), slot, celsius)
            for identifier, percent in reading.get("h", {}).items():
                self._accumulate(humidity.setdefault(identifier, {}), slot, percent)
                celsius = reading.get("t", {}).get(identifier)
                if celsius is None:
                    continue
                self._accumulate(absolute_humidity.setdefault(identifier, {}), slot,
                                 absolute_humidity_g_m3(celsius, percent))
            if "v" in reading:
                self._accumulate(battery, slot, reading["v"])

        return {
            "now": now,
            "from": start,
            "to": now,
            "window_seconds": window_seconds,
            "bucket_seconds": bucket_seconds,
            "readings": len(selected),
            "sensors": {identifier: self._finish(buckets, DECIMALS_CELSIUS)
                        for identifier, buckets in sorted(sensors.items())},
            "humidity": {identifier: self._finish(buckets, DECIMALS_HUMIDITY)
                         for identifier, buckets in sorted(humidity.items())},
            "absolute_humidity": {identifier: self._finish(buckets, DECIMALS_ABSOLUTE_HUMIDITY)
                                  for identifier, buckets in sorted(absolute_humidity.items())},
            "battery": self._finish(battery, DECIMALS_VOLTS),
            "dust": {channel: self._finish(buckets, DECIMALS_DUST)
                     for channel, buckets in sorted(dust.items())},
            "outdoor_dust": {channel: self._finish(buckets, DECIMALS_DUST)
                             for channel, buckets in sorted(outdoor_dust.items())},
            # Fraction 0..1, so it shares the percent axis with link quality.
            "tablet": self._finish(tablet, RATIO_DECIMALS),
            "link": self._finish_link(link),
        }

    @staticmethod
    def _accumulate_link(buckets, slot, reading, expected_step):
        """Counts, not averaged rates: a bucket's score comes from its own totals.

        Averaging per-reading scores would weight a bucket holding two readings the same as
        one holding sixty, which is exactly wrong when the interesting buckets are the ones
        where delivery collapsed and few readings got through at all.
        """
        bucket = buckets.setdefault(slot, {"readings": 0, "attempts": 0, "arrived": 0,
                                           "expected": 0, "first_try": 0})
        bucket["readings"] += 1
        bucket["attempts"] += reading["a_last"]
        bucket["arrived"] += reading.get("copies", 1)
        bucket["expected"] += expected_step
        if reading["a_last"] == FIRST_ATTEMPT:
            bucket["first_try"] += 1

    @staticmethod
    def _finish_link(buckets):
        """One quality curve, shaped like every other series so the same chart draws it.

        mean/min/max carry the same value: a bucket's score is one number, and giving it a
        band would draw a spread that does not exist. The components each bucket was scored
        from travel alongside, so the page can explain a dip without another request.
        """
        return {
            "quality": [
                {"ts": slot,
                 "mean": round(quality_score(b["readings"], b["expected"], b["attempts"]),
                               RATIO_DECIMALS),
                 "min": round(quality_score(b["readings"], b["expected"], b["attempts"]),
                              RATIO_DECIMALS),
                 "max": round(quality_score(b["readings"], b["expected"], b["attempts"]),
                              RATIO_DECIMALS),
                 "n": b["readings"],
                 "delivery": round(b["readings"] / b["expected"], RATIO_DECIMALS)
                             if b["expected"] else 0.0,
                 "attempts_per_reading": round(b["attempts"] / b["readings"], RATIO_DECIMALS),
                 "missed": max(0, b["expected"] - b["readings"])}
                for slot, b in sorted(buckets.items())],
        }

    @staticmethod
    def _accumulate(buckets, slot, value):
        bucket = buckets.get(slot)
        if bucket is None:
            buckets[slot] = {"sum": value, "min": value, "max": value, "n": 1}
            return
        bucket["sum"] += value
        bucket["min"] = min(bucket["min"], value)
        bucket["max"] = max(bucket["max"], value)
        bucket["n"] += 1

    @staticmethod
    def _finish(buckets, decimals):
        return [{"ts": slot,
                 "mean": rounded(bucket["sum"] / bucket["n"], decimals),
                 "min": rounded(bucket["min"], decimals),
                 "max": rounded(bucket["max"], decimals),
                 "n": bucket["n"]}
                for slot, bucket in sorted(buckets.items())]


class LinkTracker:
    """Link records for nodes whose frames are not readings, such as the air cleaner.

    Their frames carry the same seq and attempt numbers as the sensors', so the same
    summary applies; they just are not worth keeping a day of in the reading store. Only
    the link fields are kept, merged per seq exactly as the store merges retransmissions.
    """

    def __init__(self, keep_seconds):
        self.keep_seconds = keep_seconds
        self.lock = threading.Lock()
        self.records = []

    def observe(self, packet):
        if not isinstance(packet, dict) or reading_from_packet(packet) is not None:
            return
        payload = packet.get("json")
        source = packet.get("src")
        timestamp = packet.get("ts")
        if not isinstance(payload, dict) or not isinstance(source, str) \
                or not isinstance(timestamp, (int, float)):
            return
        sequence = payload.get("seq")
        attempt = payload.get("a")
        if not isinstance(sequence, int) or not isinstance(attempt, int) \
                or attempt < FIRST_ATTEMPT:
            return
        with self.lock:
            for existing in reversed(self.records[-MAX_DUPLICATE_LOOKBACK:]):
                if existing["seq"] == sequence and existing["src"] == source:
                    existing["copies"] += 1
                    existing["a_first"] = min(existing["a_first"], attempt)
                    existing["a_last"] = max(existing["a_last"], attempt)
                    return
            self.records.append({"ts": float(timestamp), "src": source, "seq": sequence,
                                 "a_first": attempt, "a_last": attempt, "copies": 1})
            horizon = time.time() - self.keep_seconds
            while self.records and self.records[0]["ts"] < horizon:
                self.records.pop(0)

    def has(self, source):
        with self.lock:
            return any(record["src"] == source for record in self.records)

    def link_quality(self, window_seconds, source):
        start = time.time() - window_seconds
        with self.lock:
            selected = [dict(record) for record in self.records
                        if record["ts"] >= start and record["src"] == source]
        return summarise_link(selected, window_seconds)


class Collector(threading.Thread):
    """Follows the bus on its own cursor and records what it finds.

    Reading the bus consumes nothing, so this competes with no other consumer. The
    cursor is the bus id of the newest reading stored, which means a restart resumes
    exactly where it stopped as long as the bus still holds that id -- and the bus
    holds an hour, so any restart shorter than that loses nothing at all.
    """

    def __init__(self, upstream, store, wait_seconds, source=None):
        super().__init__(daemon=True)
        self.upstream = upstream.rstrip("/")
        self.store = store
        self.wait_seconds = wait_seconds
        self.source = source
        self.cursor = 0
        self.gaps = 0
        self.failures = 0
        self.last_error = None
        self.last_success_at = None
        # Called with every packet, measurement or not, so a node that reports state rather
        # than readings -- the air cleaner -- is seen too.
        self.observer = None

    def _fetch(self, wait_seconds):
        query = {"since": self.cursor, "limit": UPSTREAM_PAGE_LIMIT}
        if wait_seconds:
            query["wait"] = wait_seconds
        if self.source:
            query["src"] = self.source
        url = "%s/packets?%s" % (self.upstream, urllib.parse.urlencode(query))
        with urllib.request.urlopen(url, timeout=UPSTREAM_TIMEOUT_SECONDS) as response:
            return json.loads(response.read().decode("utf-8"))

    def _ingest(self, document):
        """Stores what arrived and returns whether the page was cut short."""
        packets = document.get("packets") or []
        # A first start reads from id 0, so everything the bus has already evicted
        # counts as "dropped" -- normal, and not worth alarming about. Only a cursor
        # that was actually following and then fell behind has lost anything.
        if document.get("gap") and self.cursor:
            self.gaps += 1
            log("cursor %d fell behind the bus, %s readings were dropped"
                % (self.cursor, document.get("dropped")))
        stored = 0
        for packet in packets:
            if self.observer is not None:
                self.observer(packet)
            reading = reading_from_packet(packet)
            if reading is not None:
                self.store.append(reading)
                stored += 1
        # `last_id` is the bus's newest id overall, not this page's. Advancing to it is
        # only safe once the bus says nothing was held back, otherwise everything the
        # limit cut off would be skipped -- silently, which is the worst kind.
        if document.get("more") and packets:
            self.cursor = packets[-1]["id"]
        elif isinstance(document.get("last_id"), int):
            self.cursor = document["last_id"]
        return stored, bool(document.get("more"))

    def run(self):
        self.cursor = self.store.last_id()
        log("following %s from id %d" % (self.upstream, self.cursor))
        backoff = RETRY_FIRST_SECONDS
        caught_up = False
        while True:
            try:
                document = self._fetch(self.wait_seconds if caught_up else 0)
                stored, more = self._ingest(document)
                caught_up = not more
                if caught_up:
                    self.store.maybe_compact()
                if stored:
                    self.last_success_at = time.time()
                backoff = RETRY_FIRST_SECONDS
                self.last_error = None
            except (urllib.error.URLError, OSError, ValueError) as error:
                self.failures += 1
                self.last_error = str(error)
                # Nothing is lost by waiting: the bus keeps an hour, so the cursor
                # picks up every packet once it answers again.
                log("bus unreachable (%s), retrying in %.0f s" % (error, backoff))
                time.sleep(backoff)
                backoff = min(RETRY_MAX_SECONDS, backoff * RETRY_GROWTH)
                caught_up = False

    def stats(self):
        return {
            "upstream": self.upstream,
            "cursor": self.cursor,
            "gaps": self.gaps,
            "failures": self.failures,
            "last_error": self.last_error,
            "last_stored_ts": self.last_success_at,
        }


def bootstrap(store, path, history_seconds):
    """Seeds an empty store from the bus's own JSON Lines file, once.

    The bus persists far more than it retains -- its file is only compacted at a size
    cap, not at the retention boundary -- so on a first start there is usually a day or
    more of real history sitting there that would otherwise be thrown away at the next
    compaction. Read-only, and only when this store has nothing of its own.
    """
    if not path or store.stats()["readings"]:
        return
    horizon = time.time() - history_seconds
    seeded = 0
    try:
        with open(path) as handle:
            for line in handle:
                line = line.strip()
                if not line:
                    continue
                try:
                    packet = json.loads(line)
                except ValueError:
                    continue
                if not isinstance(packet, dict) or packet.get("ts", 0) < horizon:
                    continue
                reading = reading_from_packet(packet)
                if reading is not None:
                    store.append(reading)
                    seeded += 1
    except FileNotFoundError:
        return
    except OSError as error:
        log("cannot bootstrap from %s: %s" % (path, error))
        return
    log("bootstrapped %d readings from %s" % (seeded, path))


class ChargerController(threading.Thread):
    """Keeps the kiosk tablet's battery between CHARGE_START and CHARGE_STOP percent.

    Decides from the tablet's latest report and sends an absolute command -- {"charger":
    "on"} or {"charger": "off"} -- down the bus to the dust node, which floats or drives
    its charger pin. Absolute and idempotent on purpose: the bus may deliver a command
    twice or not at all, and "on" twice is still "on", where "toggle" twice is a fault.

    The decision is re-sent every CHARGER_REFRESH_SECONDS even when nothing changed, which
    is what keeps the node's 30-minute failsafe from releasing the pin while "off" is still
    wanted -- and what lets a lost command be corrected within minutes.
    """

    def __init__(self, store, upstream, node):
        super().__init__(daemon=True)
        self.store = store
        self.upstream = upstream.rstrip("/")
        self.node = node
        self.lock = threading.Lock()
        self.desired = None
        self.reason = "no decision yet"
        self.level = None
        self.charging = None
        self.reported_at = None
        self.sent_at = 0.0
        self.last_command = None
        # Pick up where the last run left off. Without this every restart of the service
        # forgot the tablet, called it silent and switched the charger ON until the next
        # report arrived. The staleness rule still applies to the restored report.
        restored = store.latest_tablet()
        if restored is not None:
            self.reported_at, self.level, self.charging = restored

    def report(self, level_percent, charging):
        with self.lock:
            self.level = level_percent
            self.charging = charging
            self.reported_at = time.time()
        self.store.add_tablet(level_percent, charging)
        self.decide_and_send()

    def _decide(self, now):
        if self.reported_at is None or now - self.reported_at > TABLET_STALE_SECONDS:
            return CHARGER_ON, "no battery report for %d min: charging to be safe" % (
                TABLET_STALE_SECONDS // 60)
        if self.level <= CHARGE_START_PERCENT:
            return CHARGER_ON, "at or below %d%%" % CHARGE_START_PERCENT
        if self.level >= CHARGE_STOP_PERCENT:
            return CHARGER_OFF, "at or above %d%%" % CHARGE_STOP_PERCENT
        # Between the thresholds nothing changes -- that gap is what stops it flapping.
        # With no earlier decision, charging is the side to err on.
        return self.desired or CHARGER_ON, "between %d%% and %d%%: holding" % (
            CHARGE_START_PERCENT, CHARGE_STOP_PERCENT)

    def _node_disagrees(self, state):
        """True when the node's own frames show the pin in the other state.

        Only a frame sent well after our last command counts: before that the command may
        simply still be in flight. The common cause is a node that rebooted -- its pin comes
        back floating (charger on) and it would otherwise wait for the next refresh, up to
        five minutes, before cutting again.
        """
        pin = self.store.latest_charger_pin(self.node)
        if pin is None:
            return False
        frame_at, cut = pin
        if frame_at < self.sent_at + CHARGER_CONFIRM_SECONDS:
            return False
        return bool(cut) != (state == CHARGER_OFF)

    def decide_and_send(self):
        now = time.time()
        with self.lock:
            state, reason = self._decide(now)
            changed = state != self.desired
            due = (now - self.sent_at >= CHARGER_REFRESH_SECONDS
                   or self._node_disagrees(state))
            self.desired, self.reason = state, reason
            if not (changed or due):
                return
            self.sent_at = now
        if changed:
            log("charger %s: %s" % (state, reason))
        self._send(state)

    def _send(self, state):
        # gw is the node itself: it fetches its own commands over WiFi, and a command with a
        # gateway named is skipped by every other gateway, so the watchdog does not also
        # relay it over ESP-NOW.
        query = urllib.parse.urlencode({"dst": self.node, "gw": self.node,
                                        "ttl": CHARGER_COMMAND_TTL_SECONDS})
        request = urllib.request.Request(
            "%s/commands?%s" % (self.upstream, query),
            data=json.dumps({"charger": state}).encode("utf-8"),
            headers={"Content-Type": "application/json"}, method="POST")
        outcome = {"state": state, "at": time.time()}
        try:
            with urllib.request.urlopen(request, timeout=UPSTREAM_TIMEOUT_SECONDS) as response:
                outcome["queued"] = json.loads(response.read().decode("utf-8")).get("id")
        except (urllib.error.URLError, OSError, ValueError) as error:
            outcome["error"] = str(error)
            log("charger command %s not queued: %s" % (state, error))
            with self.lock:
                self.sent_at = 0.0          # retry on the next tick, not in five minutes
        with self.lock:
            self.last_command = outcome

    def run(self):
        while True:
            time.sleep(CHARGER_TICK_SECONDS)
            try:
                self.decide_and_send()
            except Exception as error:      # the loop must outlive any single failure
                log("charger tick failed: %s" % error)

    def status(self):
        now = time.time()
        pin = self.store.latest_charger_pin(self.node)
        with self.lock:
            return {
                "level": self.level,
                "charging": self.charging,
                "reported_at": self.reported_at,
                "report_age_seconds": round(now - self.reported_at, 1)
                                      if self.reported_at else None,
                "desired": self.desired,
                "reason": self.reason,
                "last_command": self.last_command,
                # What the node says it is actually doing, from its own frames.
                "node_pin_cut": pin[1] if pin else None,
                "node_pin_age_seconds": round(now - pin[0], 1) if pin else None,
                "thresholds": [CHARGE_START_PERCENT, CHARGE_STOP_PERCENT],
                "node": self.node,
            }


class CleanerController(threading.Thread):
    """Relays fan and mute commands to the air cleaner node and tracks what it reports.

    Every command carries an id -- milliseconds since the epoch, so it keeps increasing
    across restarts of this service -- and the node echoes the newest it applied as "cid".
    It ignores an id it has already seen, which is what makes re-sending safe: a copy that
    arrives after the panel took over cannot switch the cleaner back on.

    One command is outstanding at a time. A newer one replaces it, because each is absolute
    and only the latest is what was asked for. Fan and mute are merged into it so changing
    one while the other is still in flight does not drop the first.

    In auto mode the speed follows the living room's PM2.5. Whoever sets a speed by other
    means takes over and turns auto off: a speed from the page, or the cleaner's own panel --
    the node yields to the panel, and auto would only have its commands refused.
    """

    def __init__(self, upstream, node, store, data_dir):
        super().__init__(daemon=True)
        self.upstream = upstream.rstrip("/")
        self.node = node
        self.store = store
        self.path = os.path.join(data_dir, CLEANER_STATE_FILENAME)
        self.auto = CLEANER_AUTO_DEFAULT
        self.auto_reason = None
        self.auto_pm25 = None
        self.auto_target = None
        self.auto_checked_at = 0.0
        self._load()
        self.lock = threading.Lock()
        self.frame = None
        self.frame_at = None
        self.pending = None
        self.pending_since = None
        self.sent_at = 0.0
        self.last_error = None
        self.last_outcome = None
        self.next_id = 0

    def _load(self):
        try:
            with open(self.path) as handle:
                document = json.load(handle)
        except FileNotFoundError:
            return
        except (OSError, ValueError) as error:
            log("cleaner state unreadable, auto %s: %s" % (self.auto, error))
            return
        if isinstance(document.get("auto"), bool):
            self.auto = document["auto"]
            self.auto_reason = document.get("auto_reason")

    def _save(self):
        temporary = self.path + ".tmp"
        try:
            with open(temporary, "w") as handle:
                json.dump({"auto": self.auto, "auto_reason": self.auto_reason}, handle)
            os.replace(temporary, self.path)
        except OSError as error:
            log("cleaner state not saved: %s" % error)

    def set_auto(self, enabled, reason):
        with self.lock:
            if self.auto == enabled:
                return
            self.auto = enabled
            self.auto_reason = reason
            self.auto_target = None
            self.auto_checked_at = 0.0      # an enabled auto acts on the next tick
            self._save()
        log("cleaner auto %s: %s" % ("on" if enabled else "off", reason))

    def observe(self, packet):
        if not isinstance(packet, dict) or packet.get("src") != self.node:
            return
        payload = packet.get("json")
        if not isinstance(payload, dict) or payload.get("dev") != "cleaner":
            return
        with self.lock:
            self.frame = payload
            self.frame_at = packet.get("ts") if isinstance(packet.get("ts"), (int, float)) \
                else time.time()
            if self.pending is not None and isinstance(payload.get("cid"), int) \
                    and payload["cid"] >= self.pending["cid"]:
                self.last_outcome = {"cid": self.pending["cid"], "at": time.time(),
                                     "result": "refused" if payload.get("rej")
                                     and "fan" in self.pending else "applied"}
                self.pending = None

    def command(self, fan=None, mute=None):
        """Queues an absolute command from the page and sends it at once."""
        if fan is not None:
            self.set_auto(False, "speed set by hand")
        return self._queue(fan, mute)

    def _queue(self, fan=None, mute=None):
        """Queues an absolute command and sends it at once. Returns the command."""
        with self.lock:
            merged = dict(self.pending or {})
            merged.pop("cid", None)
            if fan is not None:
                merged["fan"] = fan
            if mute is not None:
                merged["mute"] = mute
            # Monotonic even if two commands land in the same millisecond.
            self.next_id = max(self.next_id + 1, int(time.time() * MILLISECONDS))
            merged["cid"] = self.next_id
            self.pending = merged
            self.pending_since = time.time()
            self.sent_at = 0.0
        self._tick()
        return merged

    def _tick(self):
        now = time.time()
        with self.lock:
            if self.pending is None:
                return
            if now - self.pending_since > CLEANER_COMMAND_GIVE_UP_SECONDS:
                log("cleaner command %s never echoed, giving up" % self.pending)
                self.last_outcome = {"cid": self.pending["cid"], "at": now,
                                     "result": "undelivered"}
                self.pending = None
                return
            if now - self.sent_at < CLEANER_RESEND_SECONDS:
                return
            self.sent_at = now
            command = dict(self.pending)
        self._send(command)

    def _send(self, command):
        query = urllib.parse.urlencode({"dst": self.node, "ttl": CLEANER_COMMAND_TTL_SECONDS})
        request = urllib.request.Request(
            "%s/commands?%s" % (self.upstream, query),
            data=json.dumps(command, separators=(",", ":")).encode("utf-8"),
            headers={"Content-Type": "application/json"}, method="POST")
        try:
            with urllib.request.urlopen(request, timeout=UPSTREAM_TIMEOUT_SECONDS):
                pass
            error = None
        except (urllib.error.URLError, OSError, ValueError) as failure:
            error = str(failure)
            log("cleaner command %s not queued: %s" % (command, error))
        with self.lock:
            self.last_error = error

    def living_pm25(self):
        value = self.store.recent_mean("pm", "pm25", LIVING_DUST_NODE)
        return calibrate_pm("pm25", value) if value is not None else None

    def _auto_tick(self):
        now = time.time()
        with self.lock:
            if not self.auto or now - self.auto_checked_at < CLEANER_AUTO_SECONDS:
                return
            self.auto_checked_at = now
            frame = self.frame if self.frame_at is not None \
                and now - self.frame_at <= CLEANER_STALE_SECONDS else None
            busy = self.pending is not None
        if frame is None or busy:
            return
        if frame.get("st") == "panel" or frame.get("rej"):
            return self.set_auto(False, "the cleaner's own panel took over")
        pm25 = self.living_pm25()
        target = auto_cleaner.next_level(pm25, frame.get("fan")) if pm25 is not None else None
        with self.lock:
            self.auto_pm25, self.auto_target = pm25, target
        if target is None or target == frame.get("fan"):
            return
        log("cleaner auto: PM2.5 %.1f ug/m3, %s -> %s" % (pm25, frame.get("fan"), target))
        self._queue(fan=target)

    def run(self):
        while True:
            time.sleep(CLEANER_TICK_SECONDS)
            try:
                self._tick()
                self._auto_tick()
            except Exception as error:      # the loop must outlive any single failure
                log("cleaner tick failed: %s" % error)

    def status(self):
        now = time.time()
        with self.lock:
            frame = dict(self.frame) if self.frame else None
            age = round(now - self.frame_at, 1) if self.frame_at else None
            return {
                "node": self.node,
                "online": age is not None and age <= CLEANER_STALE_SECONDS,
                "age_seconds": age,
                # Straight from the node: fan (asked), drv (driving), st, pnl, mute, mv...
                "state": frame,
                "pending": dict(self.pending) if self.pending else None,
                "last_outcome": self.last_outcome,
                "last_error": self.last_error,
                "levels": list(CLEANER_FAN_LEVELS),
                "auto": {
                    "enabled": self.auto,
                    # Why it was last switched, e.g. the panel took over.
                    "reason": self.auto_reason,
                    "pm25": round(self.auto_pm25, DECIMALS_DUST)
                            if self.auto_pm25 is not None else None,
                    "target": self.auto_target,
                    "edges_ug": list(auto_cleaner.LEVEL_EDGES_UG),
                    "hysteresis_ug": auto_cleaner.HYSTERESIS_UG,
                },
            }


def clamp_fan_offset(swing, offset):
    """Keeps the whole sweep inside the travel: a 30 deg sweep cannot be centred at 60."""
    half = -(-swing // 2)       # rounded up, so an odd sweep never pokes half a degree out
    limit = FAN_OFFSET_LIMIT - half
    return min(max(offset, -limit), limit)


class FanController:
    """Holds what the page asked of the fan, and the last position the fan reported.

    Both are written to disk on every change, because the position is the whole point: a
    fan that lost power must find out where its head stopped, and this file is the only
    place that knows. The ESP only claims a position once it is calibrated ("cal"), so an
    ESP that booted lost cannot overwrite the last good count with its own zero.

    The fan's own panel has priority. While it is on, each change bumps the ESP's "pc"
    counter and its power and swing are adopted here so the page follows it, and the page
    cannot change anything. "rev" counts only changes made on the page, which is how the
    ESP tells a real change from the page echoing what the panel set.
    """

    def __init__(self, data_dir):
        self.path = os.path.join(data_dir, FAN_STATE_FILENAME)
        self.lock = threading.Lock()
        self.settings = dict(FAN_DEFAULT_SETTINGS)
        self.position = None
        self.report = None
        self.report_at = None
        # Reports received, and the ESP's own sent counter ("tx") when counting began. Both
        # restart together -- when the ESP reboots or this service does -- so the difference
        # is what the link lost, not what was sent while nobody was counting.
        self.received = 0
        self.tx_baseline = 0
        self.rev = 0
        # Bumped by "set as centre"; the ESP zeroes its count when it sees it move.
        self.zero = 0
        self.panel_change = 0
        self._load()

    def _load(self):
        try:
            with open(self.path) as handle:
                document = json.load(handle)
        except FileNotFoundError:
            return
        except (OSError, ValueError) as error:
            log("fan state unreadable, starting from defaults: %s" % error)
            return
        self.settings.update({key: document["settings"][key] for key in FAN_DEFAULT_SETTINGS
                              if key in document.get("settings", {})})
        self.position = document.get("position")
        if isinstance(document.get("rev"), int):
            self.rev = document["rev"]
        if isinstance(document.get("zero"), int):
            self.zero = document["zero"]

    def _save(self):
        temporary = self.path + ".tmp"
        try:
            with open(temporary, "w") as handle:
                json.dump({"settings": self.settings, "position": self.position,
                           "rev": self.rev, "zero": self.zero}, handle)
            # Renamed into place, so a crash mid-write never leaves half a position.
            os.replace(temporary, self.path)
        except OSError as error:
            log("fan state not saved: %s" % error)

    def panel_in_control(self):
        with self.lock:
            fresh = self.report_at is not None and time.time() - self.report_at <= FAN_STALE_SECONDS
            return fresh and (self.report or {}).get("mode") in FAN_PANEL_MODES

    def update_settings(self, power=None, swing=None, offset=None):
        with self.lock:
            if power is not None:
                self.settings["power"] = power
            if swing is not None:
                self.settings["swing"] = swing
            if offset is not None:
                self.settings["offset"] = offset
            self.settings["offset"] = clamp_fan_offset(self.settings["swing"],
                                                       self.settings["offset"])
            self.rev += 1
            self._save()

    def head_is_still(self):
        """Zeroing only means something for a head the ESP holds still: swing 0, its control."""
        with self.lock:
            fresh = self.report_at is not None and time.time() - self.report_at <= FAN_STALE_SECONDS
            report = self.report or {}
            return fresh and report.get("mode") == "home" and report.get("drv") \
                and report.get("sw") == 0 and self.settings["swing"] == 0

    def set_centre_here(self):
        """The head stays put: its position becomes 0 and so does the offset holding it there."""
        with self.lock:
            self.zero += 1
            self.settings["offset"] = 0
            self.rev += 1
            self._save()

    def _adopt_panel(self, report):
        """Takes the panel's power and swing when the ESP reports a new panel change."""
        change = report.get("pc")
        if not isinstance(change, int) or change <= self.panel_change:
            return
        self.panel_change = change
        if isinstance(report.get("pw"), int) and 0 <= report["pw"] <= FAN_POWER_MAX:
            self.settings["power"] = report["pw"]
        if isinstance(report.get("sw"), int) and 0 <= report["sw"] <= FAN_TRAVEL_DEGREES:
            self.settings["swing"] = report["sw"]
        self.settings["offset"] = clamp_fan_offset(self.settings["swing"],
                                                   self.settings["offset"])
        self._save()

    def record_report(self, report):
        """Stores what the ESP said and returns what it should do, plus where it was."""
        with self.lock:
            # Taken before this report replaces it, so a booting ESP gets the last count.
            stored_position = dict(self.position) if self.position is not None else None
            previous_uptime = (self.report or {}).get("up")
            rebooted = not isinstance(previous_uptime, int) or not isinstance(report.get("up"), int) \
                or report["up"] < previous_uptime
            if rebooted:
                # The ESP counts panel changes from zero again after a boot.
                self.panel_change = 0
                self.received = 1
                tx = report.get("tx")
                self.tx_baseline = tx - 1 if isinstance(tx, int) and tx > 0 else 0
            else:
                self.received += 1
            self.report = report
            self.report_at = time.time()
            self._adopt_panel(report)
            answer = dict(self.settings, rev=self.rev, zero=self.zero)
            if stored_position is not None:
                answer.update(stored_position)
            if report.get("cal") and isinstance(report.get("pos"), int) \
                    and isinstance(report.get("ph"), int):
                self.position = {"pos": report["pos"], "ph": report["ph"]}
                self._save()
            return answer

    def status(self):
        with self.lock:
            age = round(time.time() - self.report_at, 1) if self.report_at else None
            report = dict(self.report) if self.report else None
            angle = None
            if report and report.get("cal") and isinstance(report.get("pos"), int):
                angle = round(report["pos"] / FAN_HALF_STEPS_PER_DEGREE, 1)
            return {
                "settings": dict(self.settings),
                "rev": self.rev,
                "report": report,
                "angle": angle,
                "stored_position": dict(self.position) if self.position else None,
                "online": age is not None and age <= FAN_STALE_SECONDS,
                "age_seconds": age,
                "received": self.received,
                "sent": report["tx"] - self.tx_baseline
                if report and isinstance(report.get("tx"), int) else None,
                "limits": {"power": FAN_POWER_MAX, "travel": FAN_TRAVEL_DEGREES},
            }


class HomeAssistantHandler(BaseHTTPRequestHandler):
    """Serves the page from disk and the history from memory.

    Every path answers both with and without the prefix, so the published host port
    debugs exactly like the nginx route does -- the same trick the bus uses.
    """

    protocol_version = "HTTP/1.1"
    store = None
    collector = None
    charger = None
    cleaner = None
    links = None
    fan = None
    airly = None
    forecast = None
    air_quality = None
    dziennik = None
    calendar = None
    web_dir = DEFAULT_WEB_DIR
    path_prefix = DEFAULT_PATH_PREFIX
    started_at = time.time()

    def do_GET(self):
        parsed = urllib.parse.urlsplit(self.path)
        route = self._strip_prefix(parsed.path)
        params = urllib.parse.parse_qs(parsed.query)
        if route in HEALTH_PATHS:
            return self._send_json(200, self._health_document())
        if route == "/history":
            return self._send_history(params)
        if route == "/link":
            return self._send_link(params)
        if route == "/dust/latest":
            return self._send_json(200, {"latest": self.store.latest_dust(
                self._first(params, "src"))})
        if route == "/tablet":
            return self._send_json(200, self.charger.status())
        if route == "/airly":
            return self._send_json(200, self.airly.status())
        if route == "/forecast":
            return self._send_json(200, self.forecast.status())
        if route == "/smog":
            return self._send_json(200, self._smog_document())
        if route == "/board":
            return self._send_json(200, self._board_document())
        if route == "/panel":
            return self._redirect(self.path_prefix + "/panel/")
        if route == "/cleaner":
            return self._send_json(200, self.cleaner.status())
        if route == "/fan":
            return self._send_json(200, self.fan.status())
        return self._send_static(route)

    def do_POST(self):
        route = self._strip_prefix(urllib.parse.urlsplit(self.path).path)
        if route not in ("/tablet", "/cleaner", "/fan", "/fan/report", "/fan/zero"):
            return self._send_json(405, {"error": "POST only on /tablet, /cleaner and /fan"})
        length = int(self.headers.get("Content-Length") or 0)
        if length <= 0 or length > MAX_POST_BYTES:
            return self._send_json(400, {"error": "expected a small JSON body"})
        try:
            body = json.loads(self.rfile.read(length).decode("utf-8"))
        except ValueError:
            return self._send_json(400, {"error": "body is not JSON"})
        if route == "/cleaner":
            return self._post_cleaner(body)
        if route == "/fan":
            return self._post_fan(body)
        if route == "/fan/zero":
            if not self.fan.head_is_still():
                return self._send_json(409, {"error": "the head must be still: swing 0, "
                                                      "with the fan's panel off"})
            self.fan.set_centre_here()
            return self._send_json(200, self.fan.status())
        if route == "/fan/report":
            if not isinstance(body, dict):
                return self._send_json(400, {"error": "expected a JSON object"})
            return self._send_json(200, self.fan.record_report(body))
        level = body.get("level") if isinstance(body, dict) else None
        if not isinstance(level, (int, float)) or isinstance(level, bool) \
                or not 0 <= level <= PERCENT_SCALE:
            return self._send_json(400, {"error": "level must be a percentage, 0-100"})
        charging = body.get("charging")
        if not isinstance(charging, bool):
            charging = None
        self.charger.report(float(level), charging)
        self._send_json(200, self.charger.status())

    def _post_cleaner(self, body):
        if not isinstance(body, dict):
            return self._send_json(400, {"error": "expected a JSON object"})
        fan = body.get("fan")
        mute = body.get("mute")
        auto = body.get("auto")
        if auto is not None and not isinstance(auto, bool):
            return self._send_json(400, {"error": "auto must be true or false"})
        if fan is not None and fan not in CLEANER_FAN_LEVELS:
            return self._send_json(400, {"error": "fan must be one of %s"
                                                  % ", ".join(CLEANER_FAN_LEVELS)})
        if mute is not None and not isinstance(mute, bool):
            return self._send_json(400, {"error": "mute must be true or false"})
        if fan is None and mute is None and auto is None:
            return self._send_json(400, {"error": "nothing to do: give fan, mute or auto"})
        if fan is not None or mute is not None:
            self.cleaner.command(fan, mute)
        if auto is not None:
            self.cleaner.set_auto(auto, "switched %s on the page" % ("on" if auto else "off"))
        # Accepted, not done: the node confirms in its next frame, a few seconds away.
        self._send_json(202, self.cleaner.status())

    def _post_fan(self, body):
        if not isinstance(body, dict):
            return self._send_json(400, {"error": "expected a JSON object"})
        limits = {"power": (0, FAN_POWER_MAX), "swing": (0, FAN_TRAVEL_DEGREES),
                  "offset": (-FAN_OFFSET_LIMIT, FAN_OFFSET_LIMIT)}
        values = {}
        for name, (minimum, maximum) in limits.items():
            value = body.get(name)
            if value is None:
                continue
            if not isinstance(value, int) or isinstance(value, bool) \
                    or not minimum <= value <= maximum:
                return self._send_json(400, {"error": "%s must be a whole number, %d to %d"
                                                      % (name, minimum, maximum)})
            values[name] = value
        if not values:
            return self._send_json(400, {"error": "nothing to do: give power, swing or offset"})
        if self.fan.panel_in_control():
            return self._send_json(409, {"error": "the fan's own panel is in control; "
                                                  "switch it off to control the fan from here"})
        self.fan.update_settings(**values)
        self._send_json(200, self.fan.status())

    def _strip_prefix(self, path):
        if self.path_prefix and path.startswith(self.path_prefix):
            path = path[len(self.path_prefix):]
        return path or "/"

    def _send_history(self, params):
        hours, error = self._float_param(params, "hours", 0.0, MAX_HISTORY_HOURS)
        if error:
            return self._send_json(400, {"error": error})
        window_seconds = (hours or 0) * SECONDS_PER_HOUR
        if not window_seconds:
            window_seconds = self.store.history_seconds
        bucket, error = self._float_param(params, "bucket", MIN_BUCKET_SECONDS,
                                          window_seconds)
        if error:
            return self._send_json(400, {"error": error})
        bucket = bucket or (window_seconds / DEFAULT_BUCKET_TARGET_POINTS)
        # However the query is written, the answer stays a chart's worth of points.
        bucket = max(bucket, window_seconds / MAX_BUCKET_POINTS, MIN_BUCKET_SECONDS)
        source = self._first(params, "src")
        self._send_json(200, self.store.series(window_seconds, bucket, source,
                                               self._first(params, "link_src")))

    def _send_link(self, params):
        window, error = self._float_param(params, "window", MIN_BUCKET_SECONDS,
                                          self.store.history_seconds)
        if error:
            return self._send_json(400, {"error": error})
        window = window or DEFAULT_LINK_WINDOW_SECONDS
        source = self._first(params, "src")
        # Nodes that send no readings are only known to the tracker.
        if source is not None and self.links.has(source):
            return self._send_json(200, self.links.link_quality(window, source))
        self._send_json(200, self.store.link_quality(window, source))

    def _send_static(self, route):
        if route.endswith("/"):
            route += INDEX_FILENAME
        candidate = os.path.normpath(os.path.join(self.web_dir, route.lstrip("/")))
        # normpath first, then confirm the result is still inside the web directory:
        # without this a request for /../../etc/passwd would be served happily.
        if not candidate.startswith(os.path.realpath(self.web_dir) + os.sep) \
                and candidate != os.path.realpath(self.web_dir):
            return self._send_json(403, {"error": "outside the web root"})
        try:
            with open(candidate, "rb") as handle:
                body = handle.read()
        except (FileNotFoundError, IsADirectoryError, PermissionError):
            return self._send_json(404, {"error": "no such path", "path": route})
        except OSError as error:
            return self._send_json(500, {"error": str(error)})
        extension = os.path.splitext(candidate)[1].lower()
        self._send_bytes(200, STATIC_CONTENT_TYPES.get(extension, DEFAULT_CONTENT_TYPE),
                         body)

    def _smog_document(self):
        air_quality = self.air_quality.status()
        return {"hourly": smog_hours(self.airly.status()["forecast"], air_quality.get("hourly")),
                "error": air_quality.get("error")}

    def _board_document(self):
        store = self.store
        sensors = {
            "outside_temperature": store.recent_mean("t", OUTSIDE_SENSOR_ID),
            "living_temperature": store.recent_mean("t", LIVING_SENSOR_ID),
            "living_humidity": store.recent_mean("h", LIVING_SENSOR_ID),
        }
        if sensors["living_temperature"] is not None and sensors["living_humidity"] is not None:
            sensors["living_absolute_humidity"] = absolute_humidity_g_m3(
                sensors["living_temperature"], sensors["living_humidity"])
        for channel in ("pm25", "pm10"):
            value = store.recent_mean("pm", channel, LIVING_DUST_NODE)
            sensors["living_" + channel] = calibrate_pm(channel, value) \
                if value is not None else None
        airly = self.airly.status()
        return board.build(time.time(), sensors, airly["latest"], airly["forecast"],
                           self.air_quality.status(), self.forecast.status(),
                           self.dziennik.schedule(), AIRLY_CURRENT_MAX_AGE_SECONDS,
                           self.calendar.events())

    def _redirect(self, location):
        self.send_response(301)
        self.send_header("Location", location)
        self.send_header("Content-Length", "0")
        self.end_headers()

    def _health_document(self):
        document = {
            "status": "ok",
            "service": "home-assistant",
            "time": utc_timestamp(),
            "uptime_seconds": rounded(time.time() - self.started_at, 1),
        }
        document.update(self.store.stats())
        document["collector"] = self.collector.stats()
        return document

    def _first(self, params, name):
        values = params.get(name)
        return values[0] if values else None

    def _float_param(self, params, name, minimum, maximum):
        raw = self._first(params, name)
        if raw is None:
            return None, None
        try:
            value = float(raw)
        except ValueError:
            return None, "%s must be a number" % name
        if not minimum <= value <= maximum:
            return None, "%s must be between %g and %g" % (name, minimum, maximum)
        return value, None

    def _send_json(self, status, document):
        self._send_bytes(status, JSON_CONTENT_TYPE,
                         json.dumps(document).encode("utf-8"))

    def _send_bytes(self, status, content_type, body):
        self.send_response(status)
        self.send_header("Content-Type", content_type)
        self.send_header("Content-Length", str(len(body)))
        # The page is bind-mounted and edited in place, so a cached copy would hide
        # every change until a hard reload.
        self.send_header("Cache-Control", "no-cache")
        self.end_headers()
        try:
            self.wfile.write(body)
        except (BrokenPipeError, ConnectionResetError):
            pass

    def log_message(self, message_format, *args):
        """Quiet by default: a page polling once a second would bury everything else."""
        if env_flag("HA_ACCESS_LOG", False):
            log("%s %s" % (self.address_string(), message_format % args))


def airly_timestamp(text):
    """Epoch seconds from Airly's ISO time ("2026-10-08T07:00:00.000Z"), or None."""
    try:
        return datetime.fromisoformat(text.replace("Z", "+00:00")).timestamp()
    except (AttributeError, ValueError):
        return None


def airly_reading(period):
    """A stored reading from one Airly period (current or one hour of history), or None.

    Stamped at the END of the period: an hourly average is what the air was over the hour
    up to then, and stamping the start would draw every value an hour early.
    """
    if not isinstance(period, dict):
        return None
    timestamp = airly_timestamp(period.get("tillDateTime"))
    values = {entry.get("name"): entry.get("value") for entry in period.get("values") or []
              if isinstance(entry, dict)}
    dust = {channel: float(values[name]) for name, channel in AIRLY_CHANNELS.items()
            if isinstance(values.get(name), (int, float)) and 0 <= values[name] <= PM_MAX_UG}
    if timestamp is None or not dust:
        return None
    reading = {"ts": timestamp, "t": {}, "src": AIRLY_SOURCE, "copies": 1, "apm": dust}
    for index in period.get("indexes") or []:
        if isinstance(index, dict) and index.get("name") == AIRLY_CAQI_INDEX \
                and isinstance(index.get("value"), (int, float)):
            reading["caqi"] = round(index["value"])
            reading["caqi_level"] = index.get("level")
    return reading


def airly_forecast(periods):
    """Airly's hourly PM forecast as [{"ts", "pm25", "pm10"}], stamped at each hour's start."""
    hours = []
    for period in periods or []:
        if not isinstance(period, dict):
            continue
        timestamp = airly_timestamp(period.get("fromDateTime"))
        values = {entry.get("name"): entry.get("value") for entry in period.get("values") or []
                  if isinstance(entry, dict)}
        if timestamp is not None and isinstance(values.get("PM25"), (int, float)):
            hours.append({"ts": timestamp, "pm25": values["PM25"], "pm10": values.get("PM10")})
    return hours


class AirlyPoller(threading.Thread):
    """Outdoor PM from Airly, every AIRLY_POLL_SECONDS.

    The station is chosen by installation id, or interpolated by Airly for a point when
    only coordinates are given. The first poll also stores the 24 hourly averages Airly
    returns as history, so the day chart has an outdoor line from the start rather than
    after a day. The API key is read from a Docker secret, never from the environment,
    where `docker inspect` would show it.
    """

    def __init__(self, store, key_file, installation_id, latitude, longitude):
        super().__init__(daemon=True)
        self.store = store
        self.key_file = key_file
        if installation_id:
            self.url = "%s/installation?%s" % (AIRLY_API, urllib.parse.urlencode(
                {"installationId": installation_id}))
        elif latitude and longitude:
            self.url = "%s/point?%s" % (AIRLY_API, urllib.parse.urlencode(
                {"lat": latitude, "lng": longitude}))
        else:
            self.url = None
        self.lock = threading.Lock()
        self.error = None if self.url else "no Airly location configured"
        self.polled_at = None
        self.quota_left = None
        self.forecast = []

    def _key(self):
        try:
            with open(self.key_file) as handle:
                return handle.read().strip()
        except OSError:
            return None

    def poll(self):
        key = self._key()
        if not key:
            raise RuntimeError("no Airly API key at %s" % self.key_file)
        request = urllib.request.Request(self.url, headers={
            "apikey": key, "Accept": "application/json", "Accept-Language": "en"})
        try:
            with urllib.request.urlopen(request, timeout=AIRLY_TIMEOUT_SECONDS) as response:
                document = json.loads(response.read().decode("utf-8"))
                quota = response.headers.get("X-RateLimit-Remaining-day")
        except urllib.error.HTTPError as error:
            raise RuntimeError("Airly answered HTTP %d" % error.code)
        newest = self.store.latest_ts(AIRLY_SOURCE) or 0.0
        periods = list(document.get("history") or []) + [document.get("current")]
        added = 0
        for period in periods:
            reading = airly_reading(period)
            if reading is not None and reading["ts"] > newest:
                self.store.add_in_order(reading)
                newest = reading["ts"]
                added += 1
        forecast = airly_forecast(document.get("forecast"))
        with self.lock:
            self.forecast = forecast
            self.polled_at = time.time()
            self.error = None if added or newest else "Airly returned no PM readings"
            self.quota_left = int(quota) if quota and quota.isdigit() else None
        return added

    def run(self):
        if not self.url:
            log("airly: disabled, no installation id or coordinates")
            return
        while True:
            try:
                added = self.poll()
                log("airly: %d reading(s) stored, %s requests left today"
                    % (added, self.quota_left))
                delay = AIRLY_POLL_SECONDS
            except (OSError, ValueError, RuntimeError) as error:
                with self.lock:
                    self.error = str(error)
                log("airly: %s" % error)
                delay = AIRLY_POLL_SECONDS if "HTTP 4" in str(error) else AIRLY_RETRY_SECONDS
            time.sleep(delay)

    def status(self):
        latest = None
        with self.store.lock:
            for reading in reversed(self.store.readings):
                if reading.get("src") == AIRLY_SOURCE:
                    latest = dict(reading)
                    break
        with self.lock:
            return {"latest": latest, "error": self.error, "polled_at": self.polled_at,
                    "quota_left": self.quota_left, "forecast": list(self.forecast)}


def smog_hours(airly_hours, model_hours):
    """Outdoor PM by the hour as [{"ts", "pm25", "pm10", "source"}]: Airly's own forecast
    where it has one, Open-Meteo's CAMS model after it, where Airly's 24 h end."""
    airly = [{"ts": hour["ts"], "pm25": hour["pm25"], "pm10": hour.get("pm10"),
              "source": "airly"} for hour in airly_hours or []]
    last = max([hour["ts"] for hour in airly] or [float("-inf")])
    model = [{"ts": hour["ts"], "pm25": hour.get("pm2_5"), "pm10": hour.get("pm10"),
              "source": "cams"} for hour in model_hours or []
             if isinstance(hour.get("pm2_5"), (int, float))
             and hour.get("ts", 0) > last]
    return sorted(airly + model, key=lambda hour: hour["ts"])


def columns_to_rows(block, names):
    """Open-Meteo's column arrays ({"time": [...], "x": [...]}) as one dict per time step."""
    if not isinstance(block, dict) or not isinstance(block.get("time"), list):
        return []
    rows = []
    for index, timestamp in enumerate(block["time"]):
        row = {"ts": timestamp}
        for name in names:
            values = block.get(name)
            row[name] = values[index] if isinstance(values, list) and index < len(values) \
                else None
        rows.append(row)
    return rows


class ForecastPoller(threading.Thread):
    """The Open-Meteo forecast for the house, refreshed every FORECAST_POLL_SECONDS.

    Kept whole in memory and in one JSON file, not in the reading store: a forecast is
    replaced by the next one, never accumulated, and the file means a restart serves the
    last forecast at once instead of nothing until the first fetch returns.
    """

    NAME = "forecast"
    API = FORECAST_API
    HOURLY = FORECAST_HOURLY
    DAILY = FORECAST_DAILY
    FILENAME = FORECAST_FILENAME
    POLL_SECONDS = FORECAST_POLL_SECONDS
    EXTRA_PARAMS = {"past_days": FORECAST_PAST_DAYS, "forecast_days": FORECAST_DAYS}

    def __init__(self, data_dir, latitude, longitude):
        super().__init__(daemon=True)
        self.path = os.path.join(data_dir, self.FILENAME)
        self.url = None
        if latitude and longitude:
            params = {"latitude": latitude, "longitude": longitude,
                      "hourly": ",".join(self.HOURLY), "timezone": "auto",
                      "timeformat": "unixtime"}
            if self.DAILY:
                params["daily"] = ",".join(self.DAILY)
            params.update(self.EXTRA_PARAMS)
            self.url = "%s?%s" % (self.API, urllib.parse.urlencode(params))
        self.lock = threading.Lock()
        self.forecast = self._load()
        self.error = None if self.url else "no location configured"

    def _load(self):
        try:
            with open(self.path) as handle:
                return json.load(handle)
        except (OSError, ValueError):
            return None

    def _save(self, forecast):
        temporary = self.path + ".tmp"
        try:
            with open(temporary, "w") as handle:
                json.dump(forecast, handle)
            os.replace(temporary, self.path)
        except OSError as error:
            log("%s: cannot save %s: %s" % (self.NAME, self.path, error))

    def poll(self):
        request = urllib.request.Request(self.url, headers={"Accept": "application/json"})
        with urllib.request.urlopen(request, timeout=FORECAST_TIMEOUT_SECONDS) as response:
            document = json.loads(response.read().decode("utf-8"))
        hourly = columns_to_rows(document.get("hourly"), self.HOURLY)
        if not hourly:
            raise ValueError("Open-Meteo returned no hourly %s" % self.NAME)
        forecast = {"fetched_at": time.time(),
                    "utc_offset_seconds": document.get("utc_offset_seconds"),
                    "hourly": hourly,
                    "daily": columns_to_rows(document.get("daily"), self.DAILY)}
        with self.lock:
            self.forecast = forecast
            self.error = None
        self._save(forecast)
        return len(hourly)

    def run(self):
        if not self.url:
            log("%s: disabled, no coordinates" % self.NAME)
            return
        while True:
            try:
                hours = self.poll()
                log("%s: %d hours" % (self.NAME, hours))
                delay = self.POLL_SECONDS
            except (OSError, ValueError) as error:
                with self.lock:
                    self.error = str(error)
                log("%s: %s" % (self.NAME, error))
                delay = FORECAST_RETRY_SECONDS
            time.sleep(delay)

    def status(self):
        with self.lock:
            document = dict(self.forecast or {})
            document["error"] = self.error
            return document


class AirQualityPoller(ForecastPoller):
    """Open-Meteo's air-quality model: pollen, and PM beyond Airly's forecast."""

    NAME = "air quality"
    API = AIR_QUALITY_API
    HOURLY = AIR_QUALITY_HOURLY
    DAILY = ()
    FILENAME = AIR_QUALITY_FILENAME
    POLL_SECONDS = AIR_QUALITY_POLL_SECONDS
    EXTRA_PARAMS = {"forecast_days": AIR_QUALITY_DAYS}


class DziennikPoller(threading.Thread):
    """The school diary's schedule -- tests and days off -- and its timetable, for the board.

    The last good answer is kept through any failure: a diary that is down for an hour
    should not make tomorrow's test disappear from the tablet.
    """

    def __init__(self, base_url):
        super().__init__(daemon=True)
        self.urls = [base_url.rstrip("/") + path for path in
                     (DZIENNIK_SCHEDULE_PATH, DZIENNIK_TIMETABLE_PATH)] if base_url else []
        self.lock = threading.Lock()
        self.items = []
        self.error = None

    def run(self):
        if not self.urls:
            log("dziennik: disabled, no URL")
            return
        while True:
            try:
                items = []
                for url in self.urls:
                    request = urllib.request.Request(url, headers={"Accept": "application/json"})
                    with urllib.request.urlopen(request,
                                                timeout=DZIENNIK_TIMEOUT_SECONDS) as response:
                        fetched = json.loads(response.read().decode("utf-8"))
                    if not isinstance(fetched, list):
                        raise ValueError("expected a list of items from %s" % url)
                    items += fetched
                with self.lock:
                    self.items, self.error = items, None
                delay = DZIENNIK_POLL_SECONDS
            except (OSError, ValueError) as error:
                with self.lock:
                    self.error = str(error)
                log("dziennik: %s" % error)
                delay = DZIENNIK_RETRY_SECONDS
            time.sleep(delay)

    def schedule(self):
        with self.lock:
            return list(self.items)


def calendar_events(ics_bytes, now_ts):
    """Events around today from an iCal document, repeats expanded, cancelled ones left out.

    Each is {"start", "end", "all_day", "summary"}, end exclusive. An all-day event runs
    from the local midnight of its first day to that of the day after its last.
    """
    today = board.local(now_ts).date()
    window = (today - timedelta(days=1), today + timedelta(days=CALENDAR_DAYS_AHEAD))
    calendar = icalendar.Calendar.from_ical(ics_bytes)
    events = []
    for component in recurring_ical_events.of(calendar).between(*window):
        if str(component.get("STATUS", "")).upper() == "CANCELLED":
            continue
        start = component.decoded("DTSTART")
        end = component.decoded("DTEND") if "DTEND" in component else None
        all_day = not isinstance(start, datetime)
        if all_day:
            end = end or start + timedelta(days=1)
            start_ts, end_ts = board.at_hour(start, 0), board.at_hour(end, 0)
        else:
            start = start if start.tzinfo else start.replace(tzinfo=board.TIMEZONE)
            end = end if isinstance(end, datetime) else start
            end = end if end.tzinfo else end.replace(tzinfo=board.TIMEZONE)
            start_ts, end_ts = start.timestamp(), max(end.timestamp(), start.timestamp())
        events.append({"start": start_ts, "end": end_ts, "all_day": all_day,
                       "summary": str(component.get("SUMMARY", "")).strip()})
    return events


def fold_text(text):
    """Lower case, Polish letters to plain ones, and nothing but letters and digits.

    So "Imieniny  Babci!" and "imieniny-babci" fold to the same "imieninybabci", and a
    blacklist phrase matches however an event's title is spaced or punctuated.
    """
    return "".join(char for char in unidecode(text or "").lower() if char.isalnum())


class CalendarPoller(threading.Thread):
    """Personal calendars for the board, fetched as iCal from their secret addresses.

    The address file holds one address per line. Each calendar's last good document is
    kept on disk and through any failure, so a restart or an unreachable Google does not
    empty the tablet's plans. The expanded events are cached per day: parsing a calendar
    with years of history is slow on this box. Events whose title contains a phrase from
    the blacklist file, one per line, are left out; both files are re-read as they change.
    """

    def __init__(self, url_file, blacklist_file, data_dir):
        super().__init__(daemon=True)
        self.url_file = url_file
        self.blacklist_file = blacklist_file
        self.data_dir = data_dir
        self.lock = threading.Lock()
        self.documents = {}
        self.errors = {}
        self.cache_key = None
        self.cached = []
        for url in self._urls():
            try:
                with open(self._path(url), "rb") as handle:
                    self.documents[url] = handle.read()
            except OSError:
                pass

    @staticmethod
    def _lines(path):
        try:
            with open(path, encoding="utf-8") as handle:
                return [line.strip() for line in handle
                        if line.strip() and not line.lstrip().startswith("#")]
        except OSError:
            return []

    def _urls(self):
        return self._lines(self.url_file)

    def _blacklist(self):
        return [phrase for phrase in map(fold_text, self._lines(self.blacklist_file)) if phrase]

    def _path(self, url):
        # Named by a hash of the address: the address itself must not reach the disk name.
        digest = hashlib.sha256(url.encode("utf-8")).hexdigest()[:CALENDAR_FILE_HASH_CHARS]
        return os.path.join(self.data_dir, "calendar-%s.ics" % digest)

    def _fetch(self, url):
        with urllib.request.urlopen(url, timeout=CALENDAR_TIMEOUT_SECONDS) as response:
            document = response.read()
        with self.lock:
            if self.documents.get(url) == document:
                return                  # unchanged: keep the object, and so the cache
        calendar_events(document, time.time())        # refuses a document that does not parse
        with self.lock:
            self.documents[url] = document
            self.cache_key = None
        temporary = self._path(url) + ".tmp"
        try:
            with open(temporary, "wb") as handle:
                handle.write(document)
            os.replace(temporary, self._path(url))
        except OSError as error:
            log("calendar not saved: %s" % error)

    def run(self):
        while True:
            urls = self._urls()
            failed = False
            for number, url in enumerate(urls, start=1):
                try:
                    self._fetch(url)
                    error = None
                except Exception as failure:  # never log the address: it is the credential
                    error = type(failure).__name__ + (
                        ": HTTP %d" % failure.code
                        if isinstance(failure, urllib.error.HTTPError) else "")
                    failed = True
                with self.lock:
                    previous = self.errors.get(number)
                    self.errors[number] = error
                if error and error != previous:
                    log("calendar %d of %d: %s" % (number, len(urls), error))
                elif previous and not error:
                    log("calendar %d of %d: fetched again" % (number, len(urls)))
            with self.lock:
                for url in list(self.documents):
                    if url not in urls:         # an address removed from the file
                        del self.documents[url]
                        self.cache_key = None
            time.sleep(CALENDAR_RETRY_SECONDS if failed or not urls else CALENDAR_POLL_SECONDS)

    def _expanded(self, now):
        with self.lock:
            documents = list(self.documents.values())
            key = (tuple(id(document) for document in documents), board.local(now).date())
            if key == self.cache_key:
                return self.cached
        expanded = []
        for document in documents:
            try:
                expanded += calendar_events(document, now)
            except Exception as error:
                log("calendar unreadable: %s" % type(error).__name__)
        with self.lock:
            self.cache_key, self.cached = key, expanded
        return expanded

    def events(self):
        blacklist = self._blacklist()
        return [event for event in self._expanded(time.time())
                if not any(phrase in fold_text(event["summary"]) for phrase in blacklist)]


def main():
    port = env_int("HA_PORT", DEFAULT_PORT)
    data_dir = env_text("HA_DATA_DIR", DEFAULT_DATA_DIR)
    web_dir = env_text("HA_WEB_DIR", DEFAULT_WEB_DIR)
    history_seconds = env_int("HA_HISTORY_SECONDS", DEFAULT_HISTORY_SECONDS)
    persistence = Persistence(os.path.join(data_dir, "readings.jsonl"),
                              env_int("HA_MAX_FILE_BYTES", DEFAULT_MAX_FILE_BYTES),
                              env_flag("HA_PERSIST", True))
    store = ReadingStore(history_seconds,
                         env_int("HA_MAX_READINGS", DEFAULT_MAX_READINGS),
                         persistence)
    store.load()
    bootstrap(store, env_text("HA_BOOTSTRAP_FILE", ""), history_seconds)

    collector = Collector(env_text("HA_UPSTREAM", DEFAULT_UPSTREAM), store,
                          env_int("HA_POLL_WAIT_SECONDS", DEFAULT_POLL_WAIT_SECONDS),
                          env_text("HA_SENSOR_MAC", ""))
    cleaner = CleanerController(env_text("HA_UPSTREAM", DEFAULT_UPSTREAM),
                                env_text("HA_CLEANER_NODE", DEFAULT_CLEANER_NODE),
                                store, data_dir)
    links = LinkTracker(SECONDS_PER_HOUR)

    def observe(packet):
        cleaner.observe(packet)
        links.observe(packet)

    collector.observer = observe
    collector.start()
    cleaner.start()
    charger = ChargerController(store, env_text("HA_UPSTREAM", DEFAULT_UPSTREAM),
                                env_text("HA_CHARGER_NODE", DEFAULT_CHARGER_NODE))
    charger.start()
    # The house's coordinates: Airly interpolates its air there, Open-Meteo forecasts it.
    latitude = env_text("HA_LATITUDE", "")
    longitude = env_text("HA_LONGITUDE", "")
    airly = AirlyPoller(store, env_text("HA_AIRLY_KEY_FILE", DEFAULT_AIRLY_KEY_FILE),
                        env_text("HA_AIRLY_INSTALLATION_ID", ""), latitude, longitude)
    airly.start()
    forecast = ForecastPoller(data_dir, latitude, longitude)
    forecast.start()
    air_quality = AirQualityPoller(data_dir, latitude, longitude)
    air_quality.start()
    dziennik = DziennikPoller(env_text("HA_DZIENNIK_URL", DEFAULT_DZIENNIK_URL))
    dziennik.start()
    calendar = CalendarPoller(env_text("HA_CALENDAR_URL_FILE", DEFAULT_CALENDAR_URL_FILE),
                              env_text("HA_CALENDAR_BLACKLIST_FILE",
                                       DEFAULT_CALENDAR_BLACKLIST_FILE),
                              data_dir)
    calendar.start()

    HomeAssistantHandler.store = store
    HomeAssistantHandler.collector = collector
    HomeAssistantHandler.charger = charger
    HomeAssistantHandler.cleaner = cleaner
    HomeAssistantHandler.airly = airly
    HomeAssistantHandler.forecast = forecast
    HomeAssistantHandler.air_quality = air_quality
    HomeAssistantHandler.dziennik = dziennik
    HomeAssistantHandler.calendar = calendar
    HomeAssistantHandler.links = links
    HomeAssistantHandler.fan = FanController(data_dir)
    HomeAssistantHandler.web_dir = os.path.realpath(web_dir)
    HomeAssistantHandler.path_prefix = env_text("HA_PATH_PREFIX", DEFAULT_PATH_PREFIX)
    HomeAssistantHandler.started_at = time.time()

    server = ThreadingHTTPServer(("", port), HomeAssistantHandler)
    server.daemon_threads = True
    log("home-assistant on :%d serving %s, keeping %d h of readings"
        % (port, web_dir, history_seconds // int(SECONDS_PER_HOUR)))
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        log("shutting down")


if __name__ == "__main__":
    main()
