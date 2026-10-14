FROM python:3.12-alpine

# The board's calendar runs on Warsaw time, and Alpine ships no zone data.
RUN apk add --no-cache tzdata

# iCal parsing for the personal calendar, with repeating events expanded, and Unidecode to
# match blacklist phrases without Polish letters.
RUN pip install --no-cache-dir --root-user-action=ignore icalendar==6.1.0 \
    recurring-ical-events==3.3.3 Unidecode==1.3.8

COPY home_assistant.py board.py auto_cleaner.py /app/

WORKDIR /app

EXPOSE 8080

ENTRYPOINT ["python", "-u", "/app/home_assistant.py"]
