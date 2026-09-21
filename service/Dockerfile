FROM python:3.12-alpine

COPY home_assistant.py /app/home_assistant.py

WORKDIR /app

EXPOSE 8080

ENTRYPOINT ["python", "-u", "/app/home_assistant.py"]
