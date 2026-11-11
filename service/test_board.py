"""Rules behind the couch board. Run: python3 -m unittest test_board (from service/)."""

import unittest
from datetime import date, datetime

import board
from board import TIMEZONE

HOUR = 3600


def moment(year, month, day, hour=12, minute=0):
    return datetime(year, month, day, hour, minute, tzinfo=TIMEZONE)


def hourly(start, count, **values):
    first = start.timestamp()
    return [dict({"ts": first + index * HOUR}, **values) for index in range(count)]


class CalendarTest(unittest.TestCase):

    def test_easter(self):
        self.assertEqual(board.easter_sunday(2026), date(2026, 4, 5))
        self.assertEqual(board.easter_sunday(2027), date(2027, 3, 28))
        self.assertEqual(board.easter_sunday(2038), date(2038, 4, 25))

    def test_trading_sundays_2026(self):
        self.assertEqual(sorted(board.trading_sundays(2026)), [
            date(2026, 1, 25), date(2026, 3, 29), date(2026, 4, 26), date(2026, 6, 28),
            date(2026, 8, 30), date(2026, 12, 6), date(2026, 12, 13), date(2026, 12, 20)])

    def test_trading_sunday_never_falls_on_easter(self):
        sundays = board.trading_sundays(2038)
        self.assertNotIn(date(2038, 4, 25), sundays)
        self.assertIn(date(2038, 4, 18), sundays)

    def test_movable_holidays(self):
        holidays = board.public_holidays(2026)
        self.assertEqual(holidays[date(2026, 6, 4)], "Boże Ciało")
        self.assertEqual(holidays[date(2026, 5, 24)], "Zielone Świątki")
        self.assertEqual(holidays[date(2026, 12, 24)], "Wigilia")

    def test_themes(self):
        self.assertEqual(board.theme_of(date(2026, 10, 31))[0], "halloween")
        self.assertEqual(board.theme_of(date(2026, 2, 12))[0], "fat_thursday")
        self.assertEqual(board.theme_of(date(2026, 4, 6))[0], "smigus")
        self.assertEqual(board.theme_of(date(2026, 10, 13)), (None, None))

    def test_date_label(self):
        self.assertEqual(board.date_label(date(2026, 10, 13)), "wtorek, 13 października")

    def test_trading_sunday_announced_the_day_before(self):
        titles = [chip["title"] for chip in board.calendar_chips(moment(2026, 12, 12))]
        self.assertIn("Jutro niedziela handlowa", titles)

    def test_ordinary_saturday_says_nothing(self):
        self.assertEqual(board.calendar_chips(moment(2026, 10, 10)), [])

    def test_holiday_tomorrow(self):
        chips = board.calendar_chips(moment(2026, 11, 10))
        self.assertEqual(chips[0]["title"], "Jutro święto")
        self.assertEqual(chips[0]["note"], "sklepy zamknięte")

    def test_tomorrow_marked_later_today_not(self):
        self.assertTrue(board.calendar_chips(moment(2026, 11, 10))[0]["later"])
        self.assertFalse(board.calendar_chips(moment(2026, 11, 11))[0]["later"])

    def test_clock_change_countdown(self):
        self.assertEqual(board.clock_change_chips(moment(2026, 10, 24))[0]["title"],
                         "Zmiana czasu w nocy")
        self.assertEqual(board.clock_change_chips(moment(2026, 10, 22))[0]["detail"],
                         "+1 h snu")
        self.assertEqual(board.clock_change_chips(moment(2026, 10, 13)), [])


def notice(day, text):
    return {"type": "SCHOOL_NOTICE", "data": {"date": day, "text": text}}


def lesson(day, subject, category="TEST", label="Sprawdzian"):
    return {"type": "LESSON_EVENT", "data": {"date": day, "subject": subject,
                                             "category": category, "categoryLabel": label}}


class SchoolTest(unittest.TestCase):

    def test_day_off_tomorrow_then_tests_on_the_next_school_day(self):
        items = [notice("2026-10-14", "Święto Edukacji - dzień wolny od zajęć dydaktycznych: SP"),
                 lesson("2026-10-15", "Matematyka"), lesson("2026-10-20", "Historia")]
        chips = board.school_chips(moment(2026, 10, 13, 19), items)
        self.assertEqual([chip["title"] for chip in chips], ["Jutro wolne", "Czw. sprawdzian"])
        self.assertEqual(chips[0]["detail"], "Święto Edukacji")
        self.assertEqual(chips[1]["detail"], "matematyka")

    def test_friday_looks_past_the_weekend(self):
        chips = board.school_chips(moment(2026, 10, 16, 18), [lesson("2026-10-19", "Język polski")])
        self.assertEqual(chips[0]["title"], "Pon. sprawdzian")
        self.assertEqual(chips[0]["detail"], "polski")

    def test_run_of_days_off(self):
        items = [notice("2026-10-14", "Wolne - dzień wolny"), notice("2026-10-15", "dzień wolny"),
                 notice("2026-10-16", "dzień wolny")]
        chips = board.school_chips(moment(2026, 10, 13, 19), items)
        self.assertEqual(chips[0]["title"], "Jutro–pt. wolne")

    def test_teacher_absence_and_other_information_ignored(self):
        items = [{"type": "TEACHER_ABSENCE", "data": {"date": "2026-10-14"}},
                 lesson("2026-10-14", "Język polski", "OTHER_INFORMATION", "inne informacje")]
        self.assertEqual(board.school_chips(moment(2026, 10, 13, 19), items), [])

    def test_quiz_today_shown_until_the_evening(self):
        items = [lesson("2026-10-13", "Przyroda", "QUIZ", "Kartkówka")]
        self.assertEqual(board.school_chips(moment(2026, 10, 13, 15), items)[0]["title"],
                         "Dziś kartkówka")
        self.assertEqual(board.school_chips(moment(2026, 10, 13, 18), items), [])

    def test_today_test_leaves_once_its_lesson_is_over(self):
        items = [dict(lesson("2026-10-14", "Matematyka"), data=dict(
                     lesson("2026-10-14", "Matematyka")["data"], lessonNumber=2)),
                 {"type": "TIMETABLE_LESSON",
                  "data": {"lessonNumber": 2, "from": "08:55:00", "to": "09:40:00"}}]
        self.assertEqual(board.school_chips(moment(2026, 10, 14, 9, 30), items)[0]["title"],
                         "Dziś sprawdzian")
        self.assertEqual(board.school_chips(moment(2026, 10, 14, 16, 26), items), [])

    def test_day_off_today_shown_until_the_evening(self):
        items = [notice("2026-10-14", "Święto Edukacji - dzień wolny")]
        chips = board.school_chips(moment(2026, 10, 14, 15), items)
        self.assertEqual((chips[0]["title"], chips[0]["detail"]), ("Dziś wolne", "Święto Edukacji"))
        self.assertEqual(board.school_chips(moment(2026, 10, 14, 18), items), [])

    def test_evening_of_a_run_of_days_off_starts_at_tomorrow(self):
        items = [notice("2026-10-14", "dzień wolny"), notice("2026-10-15", "dzień wolny")]
        chips = board.school_chips(moment(2026, 10, 14, 19), items)
        self.assertEqual(chips[0]["title"], "Jutro wolne")


def event(start, end, summary, all_day=False):
    return {"start": start.timestamp(), "end": end.timestamp(), "summary": summary,
            "all_day": all_day}


class PersonalCalendarTest(unittest.TestCase):

    def titles(self, now, events):
        """(when, what): what the event is is the chip's title, when it is the detail."""
        return [(chip["detail"], chip["title"]) for chip in board.personal_chips(now, events)]

    def test_today_then_tomorrow(self):
        events = [event(moment(2026, 10, 15, 9), moment(2026, 10, 15, 10), "Dentysta"),
                  event(moment(2026, 10, 14, 17, 30), moment(2026, 10, 14, 18), "Basen")]
        self.assertEqual(self.titles(moment(2026, 10, 14, 15), events),
                         [("Dziś 17:30", "Basen"), ("Jutro 9:00", "Dentysta")])

    def test_finished_and_later_events_left_out(self):
        events = [event(moment(2026, 10, 14, 8), moment(2026, 10, 14, 9), "Rano"),
                  event(moment(2026, 10, 16, 9), moment(2026, 10, 16, 10), "Pojutrze")]
        self.assertEqual(self.titles(moment(2026, 10, 14, 15), events), [])

    def test_under_way_says_until_when(self):
        events = [event(moment(2026, 10, 14, 14), moment(2026, 10, 14, 16, 15), "Zebranie")]
        self.assertEqual(self.titles(moment(2026, 10, 14, 15), events),
                         [("Dziś do 16:15", "Zebranie")])

    def test_all_day(self):
        events = [event(moment(2026, 10, 15, 0), moment(2026, 10, 16, 0), "Urodziny Ani", True)]
        self.assertEqual(self.titles(moment(2026, 10, 14, 15), events),
                         [("Jutro", "Urodziny Ani")])

    def test_tomorrow_marked_later_today_not(self):
        events = [event(moment(2026, 10, 14, 17), moment(2026, 10, 14, 18), "Basen"),
                  event(moment(2026, 10, 15, 9), moment(2026, 10, 15, 10), "Dentysta")]
        chips = board.personal_chips(moment(2026, 10, 14, 15), events)
        self.assertEqual([chip["later"] for chip in chips], [False, True])

    def test_none_left_out(self):
        events = [event(moment(2026, 10, 14, hour), moment(2026, 10, 14, hour + 1), str(hour))
                  for hour in range(16, 22)]
        events.append(event(moment(2026, 10, 15, 0), moment(2026, 10, 16, 0), "Imieniny", True))
        self.assertEqual(len(board.personal_chips(moment(2026, 10, 14, 15), events)), 7)


class NearChipsTest(unittest.TestCase):

    def test_today_before_tomorrow_whatever_the_source(self):
        items = [lesson("2026-10-21", "Historia")]
        events = [event(moment(2026, 10, 20, 14, 45), moment(2026, 10, 20, 16), "Karate")]
        chips = board.near_chips(moment(2026, 10, 20, 8), items, events)
        self.assertEqual([chip["title"] for chip in chips], ["Karate", "Jutro sprawdzian"])

    def test_day_by_time_all_day_first(self):
        items = [lesson("2026-10-21", "Historia")]
        events = [event(moment(2026, 10, 21, 7, 30), moment(2026, 10, 21, 8), "Dentysta")]
        chips = board.near_chips(moment(2026, 10, 20, 19), items, events)
        self.assertEqual([chip["title"] for chip in chips], ["Jutro sprawdzian", "Dentysta"])

    def test_board_keeps_today_before_tomorrows_day_off(self):
        items = [notice("2026-10-14", "Święto Edukacji - dzień wolny od zajęć dydaktycznych: SP")]
        events = [event(moment(2026, 10, 13, 17), moment(2026, 10, 13, 18), "Karate")]
        document = board.build(moment(2026, 10, 13, 15).timestamp(), {}, None, None, None, None,
                               items, 0, events)
        titles = [chip["title"] for chip in document["chips"]
                  if chip["icon"] in ("calendar", "school-off")]
        self.assertEqual(titles, ["Karate", "Jutro wolne"])


class TimedChipTest(unittest.TestCase):

    def test_test_gets_its_lesson_hours(self):
        items = [dict(lesson("2026-10-15", "Matematyka"), data=dict(
                     lesson("2026-10-15", "Matematyka")["data"], lessonNumber=2)),
                 {"type": "TIMETABLE_LESSON",
                  "data": {"lessonNumber": 2, "from": "08:55:00", "to": "09:40:00"}}]
        chip = board.school_chips(moment(2026, 10, 14, 15), items)[0]
        self.assertEqual((chip["starts_at"], chip["ends_at"]),
                         (moment(2026, 10, 15, 8, 55).timestamp(),
                          moment(2026, 10, 15, 9, 40).timestamp()))

    def test_timed_event_carries_its_hours_all_day_does_not(self):
        events = [event(moment(2026, 10, 14, 17), moment(2026, 10, 14, 18), "Basen"),
                  event(moment(2026, 10, 15, 0), moment(2026, 10, 16, 0), "Imieniny", True)]
        chips = board.personal_chips(moment(2026, 10, 14, 15), events)
        self.assertEqual(chips[0]["starts_at"], moment(2026, 10, 14, 17).timestamp())
        self.assertNotIn("starts_at", chips[1])


class AllDayAndWeekAheadTest(unittest.TestCase):

    def test_all_day_today_gone_after_six_pm(self):
        events = [event(moment(2026, 10, 14, 0), moment(2026, 10, 15, 0), "Urodziny", True)]
        self.assertEqual(len(board.personal_chips(moment(2026, 10, 14, 17, 59), events)), 1)
        self.assertEqual(board.personal_chips(moment(2026, 10, 14, 18), events), [])

    def test_all_day_running_into_tomorrow_moves_to_tomorrow(self):
        events = [event(moment(2026, 10, 14, 0), moment(2026, 10, 16, 0), "Wyjazd", True)]
        chips = board.personal_chips(moment(2026, 10, 14, 19), events)
        self.assertEqual((chips[0]["title"], chips[0]["detail"]), ("Wyjazd", "Jutro"))

    def test_fills_up_to_four_from_the_week(self):
        now = moment(2026, 10, 14, 19)
        events = [event(moment(2026, 10, 15, 14, 45), moment(2026, 10, 15, 15, 30), "Karate"),
                  event(moment(2026, 10, 16, 17), moment(2026, 10, 16, 18), "Angielski"),
                  event(moment(2026, 10, 18, 0), moment(2026, 10, 19, 0), "Imieniny", True),
                  event(moment(2026, 10, 21, 9), moment(2026, 10, 21, 10), "Za tydzień")]
        items = [lesson("2026-10-20", "Matematyka")]
        chips = board.week_ahead_chips(now, events, items, 1)
        self.assertEqual([(chip["title"], chip["detail"]) for chip in chips],
                         [("Angielski", "Pt. 17:00"), ("Imieniny", "Niedz."),
                          ("Wt. sprawdzian", "matematyka")])

    def test_nothing_added_with_four_shown(self):
        events = [event(moment(2026, 10, 16, 17), moment(2026, 10, 16, 18), "Angielski")]
        self.assertEqual(board.week_ahead_chips(moment(2026, 10, 14, 19), events, [], 4), [])

    def test_next_school_day_tests_not_repeated(self):
        items = [lesson("2026-10-19", "Historia")]
        self.assertEqual(board.week_ahead_chips(moment(2026, 10, 16, 19), [], items, 1), [])


class AirTest(unittest.TestCase):

    def test_european_index_bands(self):
        self.assertEqual(board.air_band(5, None), 1)
        self.assertEqual(board.air_band(6, None), 2)
        self.assertEqual(board.air_band(20.6, 25.6), 3)
        self.assertEqual(board.air_band(51, None), 4)
        self.assertEqual(board.air_band(141, None), 6)
        self.assertEqual(board.air_band(None, None), None)

    def test_the_worse_pollutant_sets_the_band(self):
        self.assertEqual(board.air_band(4, 46), 3)

    def test_indoor_scale_is_tighter(self):
        self.assertEqual(board.air_band(5, None, indoor=True), 1)
        self.assertEqual(board.air_band(10, None, indoor=True), 2)
        self.assertEqual(board.air_band(16, None, indoor=True), 3)
        self.assertEqual(board.air_band(17, None, indoor=True), 4)
        self.assertEqual(board.air_band(30, None, indoor=True), 6)
        self.assertEqual(board.air_band(1, 21, indoor=True), 3)

    def test_disc_shows_pm25(self):
        self.assertEqual(board.air(20.6, 25.6)["value"], 21)


class WindowTest(unittest.TestCase):

    def advice(self, at, inside_t=22, outside_t=15, band_now=1, forecast=(), weather=None,
               humidity=45):
        weather = weather if weather is not None else hourly(at.replace(minute=0), 24,
                                                             temperature_2m=outside_t)
        return board.window_advice(at.timestamp(), {"temperature": inside_t,
                                                    "humidity": humidity, "band": 1},
                                   outside_t, band_now, list(forecast), weather)

    def test_smog_closes_whatever_the_heat(self):
        result = self.advice(moment(2026, 7, 1, 14), inside_t=27, outside_t=20, band_now=4)
        self.assertEqual((result["level"], result["state"], result["detail"]),
                         ("bad", "closed", "smog"))

    def test_moderate_air_already_keeps_it_shut(self):
        result = self.advice(moment(2026, 7, 1, 14), inside_t=27, outside_t=20, band_now=3)
        self.assertEqual((result["level"], result["state"]), ("warn", "closed"))

    def test_smog_forecast_ignored_by_day(self):
        at = moment(2026, 10, 13, 14)
        result = self.advice(at, forecast=[(at.timestamp() + 1 * HOUR, 3)])
        self.assertNotEqual(result["detail"], "smog od 15")

    def test_smog_forecast_ignored_in_the_evening(self):
        at = moment(2026, 10, 13, 21)
        result = self.advice(at, forecast=[(at.timestamp() + 2 * HOUR, 3)])
        self.assertNotIn("smog", result["detail"])

    def test_night_forecast_reaches_morning(self):
        at = moment(2026, 10, 13, 22)
        result = self.advice(at, forecast=[(at.timestamp() + 5 * HOUR, 3)])
        self.assertEqual(result["detail"], "smog od 3")

    def test_forecast_after_morning_ignored_at_night(self):
        at = moment(2026, 10, 14, 1)
        result = self.advice(at, forecast=[(at.timestamp() + 7 * HOUR, 3)])
        self.assertNotIn("smog", result["detail"])

    def test_cold_night_suggests_closing(self):
        result = self.advice(moment(2026, 10, 13, 21), inside_t=22, outside_t=6)
        self.assertEqual(result["title"], "Na noc lepiej zamknięte")
        self.assertTrue(result["night"])

    def test_warm_room_cool_clean_air(self):
        result = self.advice(moment(2026, 6, 10, 15), inside_t=26, outside_t=19)
        self.assertEqual((result["state"], result["level"]), ("open", "good"))

    def test_hot_outside(self):
        result = self.advice(moment(2026, 7, 10, 15), inside_t=24, outside_t=31)
        self.assertEqual(result["state"], "closed")

    def test_cold_clean_day_is_a_short_airing(self):
        result = self.advice(moment(2026, 1, 10, 11), inside_t=21, outside_t=0, humidity=65)
        self.assertEqual((result["title"], result["detail"]), ("Krótkie wietrzenie", "osuszy"))

    def test_rain(self):
        at = moment(2026, 10, 13, 11)
        result = self.advice(at, weather=hourly(at.replace(minute=0), 4, precipitation=1.0,
                                                temperature_2m=12))
        self.assertEqual(result["detail"], "pada")

    def test_unknown_outdoor_air_gives_no_advice(self):
        self.assertIsNone(self.advice(moment(2026, 10, 13, 11), band_now=None))


class WeatherTest(unittest.TestCase):

    def forecast(self, day, **values):
        start = datetime(day.year, day.month, day.day, tzinfo=TIMEZONE)
        rows = hourly(start, 72, **dict({"temperature_2m": 10, "weather_code": 3}, **values))
        daily = [{"ts": start.timestamp() + index * 86400, "temperature_2m_max": 14,
                  "temperature_2m_min": 5, "weather_code": 3,
                  "sunset": start.timestamp() + index * 86400 + 18 * HOUR}
                 for index in range(3)]
        return {"hourly": rows, "daily": daily}

    def test_day_then_evening_periods(self):
        forecast = self.forecast(date(2026, 10, 13))
        labels = [p["label"] for p in board.weather_periods(forecast,
                                                           moment(2026, 10, 13, 9).timestamp())]
        self.assertEqual(labels, ["Dziś", "Jutro"])
        labels = [p["label"] for p in board.weather_periods(forecast,
                                                           moment(2026, 10, 13, 20).timestamp())]
        self.assertEqual(labels, ["Noc", "Jutro"])

    def test_rain_start(self):
        forecast = self.forecast(date(2026, 10, 13))
        for hour in forecast["hourly"]:
            if board.local(hour["ts"]).hour in (14, 15):
                hour.update(precipitation=1.0, precipitation_probability=80)
        periods = board.weather_periods(forecast, moment(2026, 10, 13, 9).timestamp())
        self.assertEqual(periods[0]["precipitation"], "deszcz od 14")
        self.assertEqual(periods[0]["sunset"], "18:00")
        periods = board.weather_periods(forecast, moment(2026, 10, 13, 14, 30).timestamp())
        self.assertEqual(periods[0]["precipitation"], "pada do 16")

    def set_codes(self, forecast, day, codes_by_hour):
        for hour in forecast["hourly"]:
            when = board.local(hour["ts"])
            if when.date() == day and when.hour in codes_by_hour:
                hour["weather_code"] = codes_by_hour[when.hour]

    def test_today_icon_is_the_coming_hours_not_the_morning_fog(self):
        forecast = self.forecast(date(2026, 10, 17), weather_code=0)
        for row in forecast["daily"]:
            row["weather_code"] = 45
        self.set_codes(forecast, date(2026, 10, 17), {6: 45, 7: 45, 8: 45})
        self.set_codes(forecast, date(2026, 10, 18), {6: 45, 7: 45})
        periods = board.weather_periods(forecast, moment(2026, 10, 17, 7, 20).timestamp())
        self.assertEqual([p["code"] for p in periods], [0, 0])

    def test_rain_in_the_coming_hours_wins_over_a_dry_majority(self):
        forecast = self.forecast(date(2026, 10, 13), weather_code=0)
        for hour in forecast["hourly"]:
            if board.local(hour["ts"]).hour == 12:
                hour.update(weather_code=61, precipitation=1.0, precipitation_probability=80)
        periods = board.weather_periods(forecast, moment(2026, 10, 13, 9).timestamp())
        self.assertEqual(periods[0]["code"], 61)

    def test_today_icon_looks_only_a_few_hours_ahead(self):
        forecast = self.forecast(date(2026, 10, 13), weather_code=0)
        self.set_codes(forecast, date(2026, 10, 13), {hour: 3 for hour in range(16, 22)})
        periods = board.weather_periods(forecast, moment(2026, 10, 13, 9).timestamp())
        self.assertEqual(periods[0]["code"], 0)
        periods = board.weather_periods(forecast, moment(2026, 10, 13, 14).timestamp())
        self.assertEqual(periods[0]["code"], 3)

    def test_frost_while_it_is_news(self):
        forecast = self.forecast(date(2026, 10, 13), temperature_2m=-2)
        chips = board.weather_chips(forecast, moment(2026, 10, 13, 20).timestamp())
        self.assertEqual(chips[0]["title"], "Przymrozek")

    def test_storm_and_gusts(self):
        forecast = self.forecast(date(2026, 7, 13), weather_code=95, wind_gusts_10m=75)
        titles = [c["title"] for c in board.weather_chips(forecast,
                                                          moment(2026, 7, 13, 9).timestamp())]
        self.assertEqual(titles[:2], ["Burza", "Silny wiatr"])


class ChipOrderTest(unittest.TestCase):
    def test_todays_holiday_ahead_of_tomorrows_events(self):
        now = moment(2026, 11, 11, 20, 40)
        events = [event(moment(2026, 11, 12, 12, 35), moment(2026, 11, 12, 13), "Wizyta"),
                  event(moment(2026, 11, 12, 14, 45), moment(2026, 11, 12, 16), "Karate")]
        chips = board.build(now.timestamp(), {}, None, None, None, None, [], 0, events)["chips"]
        self.assertEqual([(chip["title"], chip["later"]) for chip in chips],
                         [("Dziś święto", False), ("Wizyta", True), ("Karate", True)])

    def test_today_before_later_then_by_priority(self):
        chips = [{"title": "jutro ważne", "priority": 0, "later": True},
                 {"title": "dziś mniej ważne", "priority": 4},
                 {"title": "za tydzień", "priority": 5, "later": True},
                 {"title": "dziś ważne", "priority": 2, "later": False}]
        self.assertEqual([chip["title"] for chip in board.by_day_then_priority(chips)],
                         ["dziś ważne", "dziś mniej ważne", "jutro ważne", "za tydzień"])

    def test_tomorrows_storm_is_marked_later(self):
        weather = WeatherTest()
        forecast = weather.forecast(date(2026, 7, 13), weather_code=0)
        weather.set_codes(forecast, date(2026, 7, 14), {15: 95})
        chips = board.weather_chips(forecast, moment(2026, 7, 13, 9).timestamp())
        self.assertEqual([(chip["title"], chip["later"]) for chip in chips], [("Burza", True)])


if __name__ == "__main__":
    unittest.main()
