FROM python:3.12-alpine

# The board's calendar runs on Warsaw time, and Alpine ships no zone data.
RUN apk add --no-cache tzdata

COPY home_assistant.py board.py auto_cleaner.py /app/

WORKDIR /app

EXPOSE 8080

ENTRYPOINT ["python", "-u", "/app/home_assistant.py"]
