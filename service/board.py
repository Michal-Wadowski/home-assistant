"""The couch board: what the tablet shows, decided here rather than in the page.

Everything on the board is a judgement -- is the air good, is this a good moment to air
the room, is tomorrow a school day, are the shops open on Sunday -- and judgements belong
where they can be tested. The page only draws what this module returns.

Pure functions only: no I/O, no clock. The caller passes `now` and the data it already
holds (sensor means, Airly, Open-Meteo, the school diary), so every rule can be checked
against a fixed moment.
"""

import math
from datetime import date, datetime, timedelta
from zoneinfo import ZoneInfo

TIMEZONE = ZoneInfo("Europe/Warsaw")
SECONDS_PER_HOUR = 3600
DAYS_PER_WEEK = 7
SUNDAY = 6
SATURDAY = 5

# --- air quality: the European Air Quality Index ------------------------------------------
# EEA's 2024 revision (ETC HE Report 2024/17, Table 5.2): hourly bands built on the WHO 2021
# guidelines, much stricter than the CAQI Airly's app shows -- there PM2.5 of 20 is still
# "low". Upper bound of each band in whole ug/m3: good, fair, moderate, poor, very poor;
# anything above is extremely poor. The worse of PM2.5 and PM10 sets the band.
EAQI_PM25_UPPER_UG = (5, 15, 50, 90, 140)
EAQI_PM10_UPPER_UG = (15, 45, 120, 195, 270)
EXTREME_BAND = len(EAQI_PM25_UPPER_UG) + 1
# Indoors, where the air cleaner runs, the same six words on a much tighter scale: the first
# three bands are the cleaner's off, low and medium (auto_cleaner.py), and 30 is already the
# worst. PM10 is allowed twice as much, the ratio the European bands keep for good air.
INDOOR_PM25_UPPER_UG = (5, 10, 16, 22, 29)
INDOOR_PM10_RATIO = 2
INDOOR_PM10_UPPER_UG = tuple(bound * INDOOR_PM10_RATIO for bound in INDOOR_PM25_UPPER_UG)
# At or above this the window stays shut whatever the temperature: "moderate", past the WHO
# daily PM2.5 guideline. "Poor" and worse read as bad rather than as a warning.
SMOG_BAND = 3
BAD_SMOG_BAND = 4

# --- comfort -------------------------------------------------------------------------------
HUMIDITY_DRY_PERCENT = 35
HUMIDITY_HUMID_PERCENT = 60
ROOM_TOO_WARM_C = 24
ROOM_WARM_C = 23
ROOM_COOL_C = 19
# Outside counts as cooler or warmer only past this, so sensor noise cannot flip the advice.
TEMPERATURE_MARGIN_C = 1
# Below this outside, airing is a short burst rather than an open window.
COLD_OUTSIDE_C = 10
# An overnight low under this and a window left open makes a cold morning.
COLD_NIGHT_C = 12
EVENING_ADVICE_FROM_HOUR = 20
# From this hour until morning the smog forecast counts too, up to MORNING_HOUR: a window
# left open for the night is open for all of it. Earlier, only the air now decides.
NIGHT_SMOG_FORECAST_FROM_HOUR = 22
MORNING_HOUR = 7
WET_MM = 0.2
WET_PROBABILITY = 40
RAIN_NOW_MM = 0.3

# --- weather -------------------------------------------------------------------------------
# From this hour "today" is mostly over, so the board shows the night and tomorrow instead.
EVENING_HOUR = 18
DAYTIME_FIRST_HOUR = 6
DAYTIME_LAST_HOUR = 22
# Today's icon shows the sky of the coming hours, not the day's worst hour (an early fog
# would otherwise keep a sunny day grey from midnight on).
TODAY_ICON_AHEAD_HOURS = 4
STORM_CODES = (95, 96, 99)
SNOW_CODES = (71, 73, 75, 77, 85, 86)
STRONG_GUST_KMH = 60
HEAT_C = 30
FROST_C = 0
# Frost only matters while it is still news: in deep winter every night is below zero.
FROST_NEWS_DAY_MAX_C = 4
FROST_FROM_HOUR = 14
FROST_UNTIL_HOUR = 9
# Sunset is worth a line while the days are short.
SHORT_DAY_MONTHS = (10, 11, 12, 1, 2)
# Grains/m3 at which each pollen counts as high.
POLLEN_HIGH = {"alder_pollen": ("olcha", 100), "birch_pollen": ("brzoza", 100),
               "grass_pollen": ("trawy", 50), "mugwort_pollen": ("bylica", 50),
               "ragweed_pollen": ("ambrozja", 20)}

# --- calendar ------------------------------------------------------------------------------
WEEKDAYS = ("poniedziałek", "wtorek", "środa", "czwartek", "piątek", "sobota", "niedziela")
WEEKDAYS_SHORT = ("pon.", "wt.", "śr.", "czw.", "pt.", "sob.", "niedz.")
MONTHS_GENITIVE = ("stycznia", "lutego", "marca", "kwietnia", "maja", "czerwca", "lipca",
                   "sierpnia", "września", "października", "listopada", "grudnia")
FIXED_HOLIDAYS = {
    (1, 1): "Nowy Rok", (1, 6): "Trzech Króli", (5, 1): "Święto Pracy",
    (5, 3): "Święto Konstytucji", (8, 15): "Wniebowzięcie NMP",
    (11, 1): "Wszystkich Świętych", (11, 11): "Święto Niepodległości",
    (12, 24): "Wigilia", (12, 25): "Boże Narodzenie", (12, 26): "Drugi dzień świąt",
}
EASTER_HOLIDAYS = {0: "Wielkanoc", 1: "Poniedziałek Wielkanocny", 49: "Zielone Świątki",
                   60: "Boże Ciało"}
HOLY_SATURDAY_OFFSET = -1
FAT_THURSDAY_OFFSET = -52
PALM_SUNDAY_OFFSET = -7
# Trading Sundays: the last of these months, the one before Easter, and the three before
# Christmas Eve (two until Wigilia became a day off in 2025).
LAST_SUNDAY_TRADING_MONTHS = (1, 4, 6, 8)
CHRISTMAS_TRADING_SUNDAYS = 3
SHOPS_CLOSE_EARLY = "sklepy do 14:00"
# Clocks change on the last Sunday of these months.
DST_START_MONTH = 3
DST_END_MONTH = 10
CLOCK_CHANGE_NOTICE_DAYS = 3
NOON = 12

# --- school --------------------------------------------------------------------------------
TEST_WORDS = ("sprawdzian", "kartkówk", "test", "klasówk")
DAY_OFF_WORDS = ("wolny", "wolne")
SCHOOL_LOOKAHEAD_DAYS = 14
# Today's all-day events are news until the evening; after this hour they are left out.
ALL_DAY_SHOWN_UNTIL_HOUR = 18
# With fewer tests and events than this today and tomorrow, the board fills up with the
# next ones from the days after, as far as this many days ahead: a week would repeat
# today's weekday name.
EVENTS_SHOWN_AT_LEAST = 4
WEEK_AHEAD_DAYS = 6
# After everything about today and tomorrow.
WEEK_AHEAD_PRIORITY = 5
# What counts as an event towards EVENTS_SHOWN_AT_LEAST: tests and calendar entries.
EVENT_ICONS = ("test", "calendar")
SUBJECT_SHORT = {"Język polski": "polski", "Język angielski": "angielski",
                 "Język niemiecki": "niemiecki", "Wychowanie fizyczne": "WF"}
DETAIL_MAX_CHARS = 28

THEMES = {
    (10, 31): ("halloween", "Halloween"),
    (12, 6): ("mikolajki", "Mikołajki"),
    (12, 24): ("christmas", "Wigilia"),
    (12, 25): ("christmas", "Boże Narodzenie"),
    (12, 26): ("christmas", "Drugi dzień świąt"),
    (12, 31): ("new_year_eve", "Sylwester"),
    (1, 1): ("new_year", "Nowy Rok"),
    (3, 21): ("spring", "Pierwszy dzień wiosny"),
}


def whole(value):
    """Rounded half up, as the page rounds: Python's round(6.5) is 6, JavaScript's is 7."""
    return int(math.floor(value + 0.5))


def local(ts):
    return datetime.fromtimestamp(ts, TIMEZONE)


def at_hour(day, hour):
    return datetime(day.year, day.month, day.day, hour, tzinfo=TIMEZONE).timestamp()


# --- air -----------------------------------------------------------------------------------

def _band(value, upper_bounds):
    amount = whole(max(0.0, value))
    for band, bound in enumerate(upper_bounds, start=1):
        if amount <= bound:
            return band
    return EXTREME_BAND


def air_band(pm25, pm10, indoor=False):
    """1 (good) .. 6 (extremely poor), or None when neither is known.

    The European index outdoors; indoors the tighter scale above.
    """
    pm25_bounds, pm10_bounds = (INDOOR_PM25_UPPER_UG, INDOOR_PM10_UPPER_UG) if indoor \
        else (EAQI_PM25_UPPER_UG, EAQI_PM10_UPPER_UG)
    bands = []
    if isinstance(pm25, (int, float)):
        bands.append(_band(pm25, pm25_bounds))
    if isinstance(pm10, (int, float)):
        bands.append(_band(pm10, pm10_bounds))
    return max(bands) if bands else None


def air(pm25, pm10, source=None, indoor=False):
    band = air_band(pm25, pm10, indoor)
    if band is None:
        return None
    # The number on the disc: PM2.5 in ug/m3, the pollutant that matters here.
    shown = pm25 if isinstance(pm25, (int, float)) else pm10
    return {"band": band, "value": whole(max(0.0, shown)), "pm25": _rounded(pm25),
            "pm10": _rounded(pm10), "source": source}


def humidity_state(percent):
    if percent is None:
        return None
    if percent < HUMIDITY_DRY_PERCENT:
        return "dry"
    if percent > HUMIDITY_HUMID_PERCENT:
        return "humid"
    return "ok"


# --- calendar ------------------------------------------------------------------------------

def easter_sunday(year):
    """Gregorian Easter (the anonymous algorithm)."""
    a = year % 19
    b, c = divmod(year, 100)
    d, e = divmod(b, 4)
    f = (b + 8) // 25
    g = (b - f + 1) // 3
    h = (19 * a + b - d - g + 15) % 30
    i, k = divmod(c, 4)
    l = (32 + 2 * e + 2 * i - h - k) % 7
    m = (a + 11 * h + 22 * l) // 451
    month, day = divmod(h + l - 7 * m + 114, 31)
    return date(year, month, day + 1)


def public_holidays(year):
    holidays = {date(year, month, day): name for (month, day), name in FIXED_HOLIDAYS.items()}
    easter = easter_sunday(year)
    for offset, name in EASTER_HOLIDAYS.items():
        holidays[easter + timedelta(days=offset)] = name
    return holidays


def holiday_name(day):
    return public_holidays(day.year).get(day)


def last_sunday(year, month):
    following = date(year + month // 12, month % 12 + 1, 1)
    last = following - timedelta(days=1)
    return last - timedelta(days=(last.weekday() - SUNDAY) % DAYS_PER_WEEK)


def sunday_before(day):
    back = (day.weekday() - SUNDAY) % DAYS_PER_WEEK or DAYS_PER_WEEK
    return day - timedelta(days=back)


def trading_sundays(year):
    holidays = public_holidays(year)
    week = timedelta(days=DAYS_PER_WEEK)

    def open_one(sunday):
        while sunday in holidays:
            sunday -= week
        return sunday

    sundays = {open_one(last_sunday(year, month)) for month in LAST_SUNDAY_TRADING_MONTHS}
    sundays.add(open_one(easter_sunday(year) + timedelta(days=PALM_SUNDAY_OFFSET)))
    sunday = sunday_before(date(year, 12, 24))
    for _ in range(CHRISTMAS_TRADING_SUNDAYS):
        sundays.add(sunday)
        sunday -= week
    return sundays


def is_trading_sunday(day):
    return day.weekday() == SUNDAY and day in trading_sundays(day.year)


def theme_of(day):
    """(key, label) of the day's festive theme, or (None, None)."""
    easter = easter_sunday(day.year)
    by_easter = {easter: ("easter", "Wielkanoc"),
                 easter + timedelta(days=1): ("smigus", "Śmigus-dyngus"),
                 easter + timedelta(days=FAT_THURSDAY_OFFSET): ("fat_thursday",
                                                                "Tłusty czwartek")}
    if day in by_easter:
        return by_easter[day]
    return THEMES.get((day.month, day.day), (None, None))


def date_label(day):
    return "%s, %d %s" % (WEEKDAYS[day.weekday()], day.day, MONTHS_GENITIVE[day.month - 1])


def relative_day(day, today):
    if day == today:
        return "dziś"
    if day == today + timedelta(days=1):
        return "jutro"
    return WEEKDAYS_SHORT[day.weekday()]


# --- school --------------------------------------------------------------------------------

def _short(text):
    text = " ".join((text or "").split())
    return text if len(text) <= DETAIL_MAX_CHARS else text[:DETAIL_MAX_CHARS - 1] + "…"


def _test_kind(entry):
    label = (entry.get("categoryLabel") or "").lower()
    if entry.get("category") == "TEST" or any(word in label for word in TEST_WORDS):
        return "kartkówka" if "kartk" in label else "sprawdzian"
    return None


def lesson_hours(items):
    """{lesson number: ("08:55", "09:40")} from the diary's TIMETABLE_LESSON items."""
    hours = {}
    for item in items or []:
        data = item.get("data") if isinstance(item, dict) else None
        if item.get("type") == "TIMETABLE_LESSON" and isinstance(data, dict) \
                and isinstance(data.get("lessonNumber"), int) and data.get("from") and data.get("to"):
            hours.setdefault(data["lessonNumber"], (data["from"], data["to"]))
    return hours


def _at_clock(day, clock_text):
    hour, minute = (int(part) for part in clock_text.split(":")[:2])
    return datetime(day.year, day.month, day.day, hour, minute, tzinfo=TIMEZONE).timestamp()


def school_entries(items):
    """(tests, days_off) from the diary's SCHEDULE items, keyed by date.

    A test gets "start" and "end" timestamps when its lesson's hours are known.
    """
    tests, days_off = {}, {}
    hours = lesson_hours(items)
    for item in items or []:
        data = item.get("data") if isinstance(item, dict) else None
        if not isinstance(data, dict) or not isinstance(data.get("date"), str):
            continue
        try:
            day = date.fromisoformat(data["date"])
        except ValueError:
            continue
        if item.get("type") == "LESSON_EVENT":
            kind = _test_kind(data)
            if kind:
                subject = data.get("subject") or (data.get("description") or "").split(",")[0]
                entry = {"kind": kind, "subject": SUBJECT_SHORT.get(subject, subject.lower())}
                lesson = hours.get(data.get("lessonNumber"))
                if lesson:
                    entry.update(start=_at_clock(day, lesson[0]), end=_at_clock(day, lesson[1]))
                tests.setdefault(day, []).append(entry)
        elif item.get("type") == "SCHOOL_NOTICE":
            text = data.get("text") or ""
            if any(word in text.lower() for word in DAY_OFF_WORDS):
                days_off[day] = text.split(" - ")[0].split(":")[0].strip()
    return tests, days_off


def is_school_day(day, days_off):
    return day.weekday() < SATURDAY and holiday_name(day) is None and day not in days_off


def school_chips(now, items):
    """Tests on the next school day, and weekdays off before it.

    "Next" skips whatever is not a school day -- a weekend, a holiday, a day off -- so on
    Friday it is Monday's tests that show, and a run of days off reads as one stretch.
    Today's tests show until their lesson ends, or until the evening when its hours are not
    known; today's day off shows until the evening, like all-day events, ahead of the next
    school day's.
    """
    tests, days_off = school_entries(items)
    today = now.date()
    evening = now.hour >= ALL_DAY_SHOWN_UNTIL_HOUR
    chips = []
    if not evening and is_school_day(today, days_off) and today in tests:
        chips += _test_chips([entry for entry in tests[today]
                              if entry.get("end") is None or entry["end"] > now.timestamp()],
                             "dziś")
    next_school_day = _next_school_day(today, days_off)
    off_run = [day for day in (today + timedelta(days=offset) for offset in
                               range(1 if evening else 0,
                                     (next_school_day - today).days if next_school_day
                                     else SCHOOL_LOOKAHEAD_DAYS))
               if day in days_off and day.weekday() < SATURDAY]
    if off_run and off_run[0] <= today + timedelta(days=1):
        chips.append(_day_off_chip(off_run[0], off_run[-1], days_off, today))
    if next_school_day in tests:
        chips += _test_chips(tests[next_school_day], relative_day(next_school_day, today), True)
    return chips


def _next_school_day(today, days_off):
    """The first school day after today, or None within the lookahead."""
    for offset in range(1, SCHOOL_LOOKAHEAD_DAYS + 1):
        day = today + timedelta(days=offset)
        if is_school_day(day, days_off):
            return day
    return None


def _day_off_chip(first, last, days_off, today):
    when = relative_day(first, today)
    if last != first:
        when += "–" + WEEKDAYS_SHORT[last.weekday()]
    return {"icon": "school-off", "tone": "good", "title": "%s wolne" % when.capitalize(),
            "detail": _short(days_off.get(first)), "priority": 2, "later": first > today}


def _test_chips(entries, when, later=False):
    """`later`: not today's, so the page shows it fainter than today's."""
    return [_timed({"icon": "test", "tone": "warn",
                    "title": "%s %s" % (when.capitalize(), entry["kind"]),
                    "detail": _short(entry["subject"]), "priority": 2, "later": later}, entry)
            for entry in entries]


def _timed(chip, event):
    """The chip with its event's start and end, for the page to mark as it approaches."""
    if event.get("start") is not None and not event.get("all_day"):
        chip.update(starts_at=event["start"], ends_at=event["end"])
    return chip


# --- personal calendar ---------------------------------------------------------------------

def clock_time(ts):
    moment = local(ts)
    return "%d:%02d" % (moment.hour, moment.minute)


def personal_chips(now, events):
    """Today's events that are not over yet, then tomorrow's, earliest first.

    `events` hold start/end timestamps, end exclusive, an all_day flag and a summary. An
    event already under way says until when it runs; one spanning several days shows once,
    on the first of today and tomorrow it covers. None is left out: the page makes room.
    """
    now_ts = now.timestamp()
    today = now.date()
    tomorrow = today + timedelta(days=1)
    day_starts = {day: at_hour(day, 0) for day in (today, tomorrow)}
    after_tomorrow = at_hour(tomorrow + timedelta(days=1), 0)
    chips = []
    for event in sorted(events or [], key=lambda event: (event["start"], event["end"])):
        if event["end"] <= now_ts or event["start"] >= after_tomorrow:
            continue
        day = today if event["start"] < day_starts[tomorrow] else tomorrow
        if event.get("all_day") and day == today and now.hour >= ALL_DAY_SHOWN_UNTIL_HOUR:
            if event["end"] <= day_starts[tomorrow]:
                continue
            day = tomorrow              # runs on into tomorrow: it is tomorrow's news now
        when = relative_day(day, today).capitalize()
        if event.get("all_day"):
            title = when
        elif event["start"] <= now_ts:
            title = "%s do %s" % (when, clock_time(event["end"]))
        else:
            title = "%s %s" % (when, clock_time(event["start"]))
        chips.append(_calendar_chip(event, title, 2, day != today))
    return chips


def near_chips(now, schedule, events):
    """School and personal chips of today and tomorrow, today's first, each day by time.

    A chip without a time, an all-day one, leads its day.
    """
    chips = school_chips(now, schedule) + personal_chips(now, events)
    return sorted(chips, key=lambda chip: (chip.get("later", False), chip.get("starts_at", 0)))


def _calendar_chip(event, when, priority, later):
    """What the event is, large; when it is, underneath. `later`: not today's."""
    return _timed({"icon": "calendar", "tone": "info", "title": _short(event.get("summary")),
                   "detail": when, "priority": priority, "later": later}, event)


def week_ahead_chips(now, events, items, shown):
    """The next tests and events after tomorrow, when fewer than EVENTS_SHOWN_AT_LEAST are shown.

    `shown` is how many test and event chips today and tomorrow already have. Tests on the
    next school day are left out: school_chips shows those, even after a weekend.
    """
    missing = EVENTS_SHOWN_AT_LEAST - shown
    if missing <= 0:
        return []
    today = now.date()
    first = today + timedelta(days=2)
    last = today + timedelta(days=WEEK_AHEAD_DAYS)
    tests, days_off = school_entries(items)
    already = _next_school_day(today, days_off)
    candidates = []
    for day, entries in tests.items():
        if first <= day <= last and day != already and is_school_day(day, days_off):
            weekday = WEEKDAYS_SHORT[day.weekday()]
            candidates += [(at_hour(day, 0), chip) for chip in _test_chips(entries, weekday, True)]
    for event in events or []:
        if at_hour(first, 0) <= event["start"] < at_hour(last + timedelta(days=1), 0):
            weekday = WEEKDAYS_SHORT[local(event["start"]).weekday()].capitalize()
            title = weekday if event.get("all_day") else "%s %s" % (weekday,
                                                                    clock_time(event["start"]))
            candidates.append((event["start"], _calendar_chip(event, title, WEEK_AHEAD_PRIORITY,
                                                              True)))
    chosen = [chip for _, chip in sorted(candidates, key=lambda candidate: candidate[0])]
    return [dict(chip, priority=WEEK_AHEAD_PRIORITY) for chip in chosen[:missing]]


# --- shops, holidays, clocks ---------------------------------------------------------------

def calendar_chips(now):
    today = now.date()
    tomorrow = today + timedelta(days=1)
    chips = []
    for day, when in ((today, "Dziś"), (tomorrow, "Jutro")):
        later = day != today
        name = holiday_name(day)
        if name:
            chip = {"icon": "holiday", "tone": "info", "title": "%s święto" % when,
                    "detail": _short(name), "priority": 3, "later": later}
            if day.weekday() != SUNDAY:
                chip["note"] = "sklepy zamknięte"
            chips.append(chip)
        if is_trading_sunday(day):
            chips.append({"icon": "shop", "tone": "good",
                          "title": "%s niedziela handlowa" % when, "detail": "sklepy otwarte",
                          "priority": 3, "later": later})
        if day == easter_sunday(day.year) + timedelta(days=HOLY_SATURDAY_OFFSET):
            chips.append({"icon": "shop", "tone": "warn", "title": "%s Wielka Sobota" % when,
                          "detail": SHOPS_CLOSE_EARLY, "priority": 3, "later": later})
    chips += clock_change_chips(now)
    return chips


def clock_change_chips(now):
    today = now.date()
    for month, sleep in ((DST_START_MONTH, "−1 h snu"), (DST_END_MONTH, "+1 h snu")):
        sunday = last_sunday(today.year, month)
        days_left = (sunday - today).days
        if 0 < days_left <= CLOCK_CHANGE_NOTICE_DAYS:
            tonight = days_left == 1
            when = "w nocy" if tonight else "w niedzielę"
            return [{"icon": "clock", "tone": "info", "title": "Zmiana czasu %s" % when,
                     "detail": sleep, "priority": 4, "later": not tonight}]
        if days_left == 0 and now.hour < NOON:
            shift = "do przodu" if month == DST_START_MONTH else "wstecz"
            return [{"icon": "clock", "tone": "info", "title": "Dziś zmiana czasu",
                     "detail": "zegary o 1 h %s" % shift, "priority": 4}]
    return []


# --- weather -------------------------------------------------------------------------------

def hours_between(hourly, start_ts, end_ts):
    return [hour for hour in hourly or [] if start_ts <= hour.get("ts", 0) < end_ts]


def current_hour(hourly, now_ts):
    for hour in hourly or []:
        if hour.get("ts", 0) <= now_ts < hour.get("ts", 0) + SECONDS_PER_HOUR:
            return hour
    return None


def _number(value):
    return value if isinstance(value, (int, float)) else None


def _is_wet(hour):
    return ((_number(hour.get("precipitation")) or 0) >= WET_MM
            and (_number(hour.get("precipitation_probability")) or 0) >= WET_PROBABILITY)


def precipitation_text(hours, now_ts):
    """"deszcz od 14", "pada do 17", "śnieg od 6" -- or None when it stays dry."""
    wet = [hour for hour in hours if _is_wet(hour)]
    if not wet:
        return None
    snow = any(hour.get("weather_code") in SNOW_CODES for hour in wet)
    first = wet[0]
    if first["ts"] <= now_ts:
        end = first["ts"]
        for hour in hours:
            if hour["ts"] >= first["ts"] and _is_wet(hour):
                end = hour["ts"]
            elif hour["ts"] > end:
                break
        return "%s do %d" % ("sypie" if snow else "pada",
                             local(end + SECONDS_PER_HOUR).hour)
    return "%s od %d" % ("śnieg" if snow else "deszcz", local(first["ts"]).hour)


def _daily_for(daily, day):
    for row in daily or []:
        if isinstance(row.get("ts"), (int, float)) and local(row["ts"]).date() == day:
            return row
    return None


def _code_of(hours):
    """The sky over these hours: the worst code among the wet hours when it rains or snows,
    otherwise the most common code (the worse one on a tie), so a few foggy hours do not
    stand for a sunny day."""
    coded = [hour for hour in hours if isinstance(hour.get("weather_code"), int)]
    wet = [hour["weather_code"] for hour in coded if _is_wet(hour)]
    if wet:
        return max(wet)
    codes = [hour["weather_code"] for hour in coded]
    return max(codes, key=lambda code: (codes.count(code), code)) if codes else None


def weather_periods(forecast, now_ts):
    """Two periods: today and tomorrow, or -- from the evening -- tonight and tomorrow."""
    if not forecast or not forecast.get("hourly"):
        return []
    hourly, daily = forecast["hourly"], forecast.get("daily")
    now = local(now_ts)
    today = now.date()
    tomorrow = today + timedelta(days=1)
    periods = []
    if now.hour < EVENING_HOUR:
        row = _daily_for(daily, today)
        rest = hours_between(hourly, now_ts - SECONDS_PER_HOUR,
                             at_hour(today, DAYTIME_LAST_HOUR))
        coming = hours_between(hourly, now_ts, min(now_ts + TODAY_ICON_AHEAD_HOURS * SECONDS_PER_HOUR,
                                                   at_hour(today, DAYTIME_LAST_HOUR)))
        if row:
            code = _code_of(coming)
            period = {"label": "Dziś", "night": False,
                      "code": row.get("weather_code") if code is None else code,
                      "max": _number(row.get("temperature_2m_max")),
                      "min": _number(row.get("temperature_2m_min")),
                      "precipitation": precipitation_text(rest, now_ts)}
            if today.month in SHORT_DAY_MONTHS and _number(row.get("sunset")):
                period["sunset"] = local(row["sunset"]).strftime("%H:%M")
            periods.append(period)
    else:
        night = hours_between(hourly, now_ts - SECONDS_PER_HOUR, at_hour(tomorrow, MORNING_HOUR))
        temps = [hour["temperature_2m"] for hour in night
                 if _number(hour.get("temperature_2m")) is not None]
        if temps:
            periods.append({"label": "Noc", "night": True, "code": _code_of(night),
                            "max": None, "min": min(temps),
                            "precipitation": precipitation_text(night, now_ts)})
    row = _daily_for(daily, tomorrow)
    if row:
        day_hours = hours_between(hourly, at_hour(tomorrow, DAYTIME_FIRST_HOUR),
                                  at_hour(tomorrow, DAYTIME_LAST_HOUR))
        code = _code_of(day_hours)
        periods.append({"label": "Jutro", "night": False,
                        "code": row.get("weather_code") if code is None else code,
                        "max": _number(row.get("temperature_2m_max")),
                        "min": _number(row.get("temperature_2m_min")),
                        "precipitation": precipitation_text(day_hours, now_ts)})
    return periods


def weather_chips(forecast, now_ts):
    if not forecast or not forecast.get("hourly"):
        return []
    hourly, daily = forecast["hourly"], forecast.get("daily")
    now = local(now_ts)
    today = now.date()
    tomorrow = today + timedelta(days=1)
    ahead = hours_between(hourly, now_ts - SECONDS_PER_HOUR, at_hour(tomorrow, DAYTIME_LAST_HOUR))
    chips = []
    storms = [hour for hour in ahead if hour.get("weather_code") in STORM_CODES]
    if storms:
        when = local(storms[0]["ts"])
        chips.append({"icon": "storm", "tone": "alert", "title": "Burza",
                      "detail": "%s ok. %d" % (relative_day(when.date(), today), when.hour),
                      "priority": 0, "later": when.date() != today})
    gusts = [hour for hour in ahead
             if (_number(hour.get("wind_gusts_10m")) or 0) >= STRONG_GUST_KMH]
    if gusts:
        strongest = max(gusts, key=lambda hour: hour["wind_gusts_10m"])
        gust_day = local(strongest["ts"]).date()
        chips.append({"icon": "wind", "tone": "alert", "title": "Silny wiatr",
                      "detail": "%s, porywy %d km/h" % (
                          relative_day(gust_day, today),
                          whole(strongest["wind_gusts_10m"])), "priority": 0,
                      "later": gust_day != today})
    for day in (today, tomorrow):
        row = _daily_for(daily, day)
        if row and (_number(row.get("temperature_2m_max")) or 0) >= HEAT_C:
            chips.append({"icon": "heat", "tone": "alert", "title": "Upał",
                          "detail": "%s %d°" % (relative_day(day, today),
                                                whole(row["temperature_2m_max"])),
                          "priority": 0, "later": day != today})
            break
    today_row = _daily_for(daily, today)
    if (now.hour >= FROST_FROM_HOUR or now.hour < FROST_UNTIL_HOUR) and today_row \
            and (_number(today_row.get("temperature_2m_max")) or 0) >= FROST_NEWS_DAY_MAX_C:
        morning = today if now.hour < FROST_UNTIL_HOUR else tomorrow
        night = hours_between(hourly, now_ts, at_hour(morning, FROST_UNTIL_HOUR))
        temps = [hour["temperature_2m"] for hour in night
                 if _number(hour.get("temperature_2m")) is not None]
        if temps and min(temps) <= FROST_C:
            chips.append({"icon": "frost", "tone": "alert", "title": "Przymrozek",
                          "detail": "w nocy %d°" % whole(min(temps)), "priority": 1})
    return chips


def pollen_chips(air_quality, now_ts):
    if not air_quality or not air_quality.get("hourly"):
        return []
    today = local(now_ts).date()
    hours = hours_between(air_quality["hourly"], at_hour(today, DAYTIME_FIRST_HOUR),
                          at_hour(today, DAYTIME_LAST_HOUR))
    high = []
    for key, (name, threshold) in POLLEN_HIGH.items():
        peak = max([_number(hour.get(key)) or 0 for hour in hours] or [0])
        if peak >= threshold:
            high.append((peak / threshold, name))
    if not high:
        return []
    names = [name for _, name in sorted(high, reverse=True)]
    return [{"icon": "pollen", "tone": "warn", "title": "Pylenie wysokie",
             "detail": _short(", ".join(names)), "priority": 4}]


# --- the window ----------------------------------------------------------------------------

def _advice(level, state, title, detail, night=False):
    return {"level": level, "state": state, "title": title, "detail": detail, "night": night}


def window_advice(now_ts, inside, outside_temperature, outside_band, band_forecast, hourly):
    """Whether this is a good moment to open the living-room window.

    Smog decides first: air that is bad now keeps it shut whatever the temperatures say, and
    at night so does smog forecast before the morning, because a window left open overnight
    is open for all of it -- which is also why a cold night outweighs a stuffy room in the
    evening. By day and in the evening the air now is what counts. Only after that does comfort
    count: cooling a warm room, drying a humid one, or a short burst in the cold.
    Phrased as suggestions, never orders. None when the outdoor air is unknown.
    """
    if outside_band is None:
        return None
    now = local(now_ts)
    evening = now.hour >= EVENING_ADVICE_FROM_HOUR or now.hour < DAYTIME_FIRST_HOUR
    morning = now.date() + timedelta(days=0 if now.hour < DAYTIME_FIRST_HOUR else 1)
    horizon_end = at_hour(morning, MORNING_HOUR)
    night = now.hour >= NIGHT_SMOG_FORECAST_FROM_HOUR or now.hour < DAYTIME_FIRST_HOUR
    inside_temperature = inside.get("temperature")
    if outside_band >= SMOG_BAND:
        return _advice("bad" if outside_band >= BAD_SMOG_BAND else "warn", "closed",
                       "Lepiej zamknięte", "smog", evening)
    coming = [(ts, value) for ts, value in band_forecast or []
              if night and now_ts < ts < horizon_end and value >= SMOG_BAND]
    if coming:
        return _advice("warn", "closed", "Lepiej zamknięte",
                       "smog od %d" % local(coming[0][0]).hour, evening)
    hour = current_hour(hourly, now_ts)
    if hour and hour.get("weather_code") in STORM_CODES:
        return _advice("warn", "closed", "Lepiej zamknięte", "burza", evening)
    if hour and (_number(hour.get("precipitation")) or 0) >= RAIN_NOW_MM:
        return _advice("warn", "closed", "Lepiej zamknięte", "pada", evening)
    if outside_temperature is None or inside_temperature is None:
        return _advice("good", "open", "Powietrze czyste", "", evening)
    if evening:
        night = hours_between(hourly, now_ts, horizon_end)
        lows = [hour["temperature_2m"] for hour in night
                if _number(hour.get("temperature_2m")) is not None]
        low = min(lows + [outside_temperature])
        if low < COLD_NIGHT_C and inside_temperature <= ROOM_TOO_WARM_C:
            return _advice("warn", "closed", "Na noc lepiej zamknięte",
                           "rano %d° na dworze" % whole(low), True)
        if inside_temperature > outside_temperature + TEMPERATURE_MARGIN_C:
            return _advice("good", "tilt", "Na noc można uchylić", "noc chłodzi", True)
        return _advice("ok", "closed", "Na noc lepiej zamknięte", "ciepła noc", True)
    warmer_outside = outside_temperature > inside_temperature + TEMPERATURE_MARGIN_C
    cooler_outside = outside_temperature < inside_temperature - TEMPERATURE_MARGIN_C
    if warmer_outside and inside_temperature >= ROOM_WARM_C:
        return _advice("warn", "closed", "Lepiej zamknięte", "na dworze cieplej")
    if inside_temperature >= ROOM_TOO_WARM_C and cooler_outside:
        return _advice("good", "open", "Dobry moment na wietrzenie", "ochłodzi salon")
    if inside_temperature < ROOM_COOL_C and cooler_outside:
        return _advice("ok", "closed", "Lepiej zamknięte", "w salonie chłodno")
    stale_inside = (inside.get("band") or 0) > outside_band
    humid_inside = (inside.get("humidity") or 0) > HUMIDITY_HUMID_PERCENT and cooler_outside
    if outside_temperature < COLD_OUTSIDE_C:
        reason = "osuszy" if humid_inside else "odświeży" if stale_inside else "czyste powietrze"
        return _advice("good" if humid_inside or stale_inside else "ok", "tilt",
                       "Krótkie wietrzenie", reason)
    return _advice("good", "open", "Dobry moment na wietrzenie",
                   "osuszy" if humid_inside else "czyste powietrze")


# --- the whole board -----------------------------------------------------------------------

def outdoor_air(airly_latest, airly_forecast, air_quality, now_ts, max_age_seconds):
    """(current air, [(ts, band)] forecast): Airly first, Open-Meteo where Airly is silent."""
    current = None
    if airly_latest and now_ts - airly_latest.get("ts", 0) <= max_age_seconds:
        pm = airly_latest.get("apm") or {}
        current = air(pm.get("pm25"), pm.get("pm10"), "airly")
    model_hours = (air_quality or {}).get("hourly") or []
    if current is None:
        hour = current_hour(model_hours, now_ts)
        if hour:
            current = air(_number(hour.get("pm2_5")), _number(hour.get("pm10")), "cams")
    forecast = [(hour["ts"], air_band(hour.get("pm25"), hour.get("pm10")))
                for hour in airly_forecast or []]
    covered = max([ts for ts, _ in forecast] or [0])
    forecast += [(hour["ts"], air_band(_number(hour.get("pm2_5")), _number(hour.get("pm10"))))
                 for hour in model_hours if hour.get("ts", 0) > covered]
    return current, [(ts, value) for ts, value in forecast if value is not None]


def by_day_then_priority(chips):
    """Today's chips ahead of every later one, each group most important first.

    The sort is stable, so chips of one priority keep the order they were built in: by time.
    """
    return sorted(chips, key=lambda chip: (chip.get("later", False), chip["priority"]))


def _rounded(value, decimals=1):
    return round(value, decimals) if isinstance(value, (int, float)) else None


def build(now_ts, sensors, airly_latest, airly_forecast, air_quality, forecast, schedule,
          airly_max_age_seconds, calendar_events=None):
    """The board document. `sensors` holds the living room's and the outdoor probe's means."""
    now = local(now_ts)
    today = now.date()
    outside_air, band_forecast = outdoor_air(airly_latest, airly_forecast, air_quality,
                                             now_ts, airly_max_age_seconds)
    hourly = (forecast or {}).get("hourly") or []
    outside_temperature = sensors.get("outside_temperature")
    if outside_temperature is None:
        hour = current_hour(hourly, now_ts)
        outside_temperature = _number(hour.get("temperature_2m")) if hour else None
    living_air = air(sensors.get("living_pm25"), sensors.get("living_pm10"), "sensor",
                     indoor=True)
    living = {"temperature": _rounded(sensors.get("living_temperature")),
              "humidity": _rounded(sensors.get("living_humidity"), 0),
              "humidity_state": humidity_state(sensors.get("living_humidity")),
              "absolute_humidity": _rounded(sensors.get("living_absolute_humidity")),
              "air": living_air}
    # On the outdoor scale, so the window rule compares like with like.
    inside = {"temperature": living["temperature"], "humidity": living["humidity"],
              "band": air_band(sensors.get("living_pm25"), sensors.get("living_pm10"))}
    near = near_chips(now, schedule, calendar_events)
    shown = sum(1 for chip in near if chip["icon"] in EVENT_ICONS)
    chips = (weather_chips(forecast, now_ts) + near + calendar_chips(now)
             + pollen_chips(air_quality, now_ts)
             + week_ahead_chips(now, calendar_events, schedule, shown))
    chips = by_day_then_priority(chips)
    theme, theme_label = theme_of(today)
    today_row = _daily_for((forecast or {}).get("daily"), today)
    hour = current_hour(hourly, now_ts)
    return {
        "generated_at": now_ts,
        "today": {"date": today.isoformat(), "label": date_label(today),
                  "special": theme_label or holiday_name(today)},
        "theme": theme,
        "snowing": bool(hour and hour.get("weather_code") in SNOW_CODES),
        "sun": {"sunrise": today_row.get("sunrise") if today_row else None,
                "sunset": today_row.get("sunset") if today_row else None},
        "outside": {"temperature": _rounded(outside_temperature), "air": outside_air},
        "living": living,
        "window": window_advice(now_ts, inside, outside_temperature,
                                outside_air["band"] if outside_air else None,
                                band_forecast, hourly),
        "weather": weather_periods(forecast, now_ts),
        "chips": chips,
    }
