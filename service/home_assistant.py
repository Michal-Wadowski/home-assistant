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

    GET  /history[?hours=<h>][&bucket=<s>][&src=<mac>]   bucketed series  -> 200 JSON
    GET  /link[?window=<s>][&src=<mac>]                 link quality     -> 200 JSON
    GET  /health                                         counts and span -> 200 JSON
    GET  /                                               the page        -> 200 HTML

The page itself is served straight from the bind-mounted web directory, so editing it
needs no rebuild and no restart.

Readings are persisted as JSON Lines in HA_DATA_DIR so a restart does not blank the
chart. An unwritable directory is logged once and tolerated -- serving a live page with
no history beats refusing to serve.

Configuration: HA_UPSTREAM, HA_WEB_DIR, HA_DATA_DIR, HA_PORT, HA_PATH_PREFIX,
HA_SENSOR_MAC, HA_HISTORY_SECONDS, HA_MAX_READINGS, HA_POLL_WAIT_SECONDS,
HA_MAX_FILE_BYTES, HA_PERSIST, HA_BOOTSTRAP_FILE.
"""

import json
import os
import sys
import threading
import time
import urllib.error
import urllib.parse
import urllib.request
from datetime import datetime, timezone
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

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
FIRST_ATTEMPT = 1
RATIO_DECIMALS = 3
PERCENT = 100.0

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
    for sensor in readings_in(payload):
        identifier = sensor.get("id")
        if not isinstance(identifier, str) or not plausible_celsius(sensor.get("t")):
            continue
        temperatures[identifier] = float(sensor["t"])
    volts = payload.get("v") if isinstance(payload, dict) else None
    volts = float(volts) if plausible_volts(volts) else None
    if not temperatures and volts is None:
        return None
    reading = {"ts": float(timestamp), "t": temperatures, "copies": 1}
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
        if not selected:
            return {"window_seconds": window_seconds, "readings": 0, "bars": None,
                    "quality": LINK_QUALITY_UNKNOWN}
        readings = len(selected)
        attempts = sum(reading["a_last"] for reading in selected)
        arrived = sum(reading.get("copies", 1) for reading in selected)
        clean = sum(1 for reading in selected if reading["a_last"] == FIRST_ATTEMPT)
        # Readings the node produced, including the ones no copy of which ever arrived.
        expected = sum(step for _, step in delivery_walk(selected))
        missed = max(0, expected - readings)
        # Sent and never seen here.
        outbound_lost = max(0, attempts - arrived)
        # Arrived, but did not stop the node retrying, so their acknowledgement was lost.
        unacknowledged = max(0, arrived - readings)
        clean_rate = clean / readings
        score = quality_score(readings, expected, attempts)
        bars, quality = quality_band(score)
        return {
            "window_seconds": window_seconds,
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

    def series(self, window_seconds, bucket_seconds, source=None):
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
        battery = {}
        link = {}
        # Walked in order so a sequence gap is attributed to the bucket that noticed it.
        for reading, expected_step in delivery_walk(selected):
            slot = int(reading["ts"] // bucket_seconds) * bucket_seconds
            if "a_last" in reading:
                self._accumulate_link(link, slot, reading, expected_step)
            for identifier, celsius in reading.get("t", {}).items():
                self._accumulate(sensors.setdefault(identifier, {}), slot, celsius)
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
            "battery": self._finish(battery, DECIMALS_VOLTS),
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


class HomeAssistantHandler(BaseHTTPRequestHandler):
    """Serves the page from disk and the history from memory.

    Every path answers both with and without the prefix, so the published host port
    debugs exactly like the nginx route does -- the same trick the bus uses.
    """

    protocol_version = "HTTP/1.1"
    store = None
    collector = None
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
        return self._send_static(route)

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
        self._send_json(200, self.store.series(window_seconds, bucket, source))

    def _send_link(self, params):
        window, error = self._float_param(params, "window", MIN_BUCKET_SECONDS,
                                          self.store.history_seconds)
        if error:
            return self._send_json(400, {"error": error})
        self._send_json(200, self.store.link_quality(
            window or DEFAULT_LINK_WINDOW_SECONDS, self._first(params, "src")))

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
    collector.start()

    HomeAssistantHandler.store = store
    HomeAssistantHandler.collector = collector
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
