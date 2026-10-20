#!/usr/bin/env bash
# Copies the sources to minipc and rebuilds home-assistant-service there.
# The compose service and nginx route are set up once in ~/docker on minipc.
set -euo pipefail

PROJECT_DIR="$(cd "$(dirname "$0")/.." && pwd)"
BUILD_DIR=/mnt/minipc/home/michal/docker/home-assistant-build
SERVICE=home-assistant-service
HEALTH_URL=http://192.168.0.52:8091/
HEALTH_ATTEMPTS=60

# --delete keeps the copy exact, but leaves excluded files already on minipc alone (backups)
rsync -a --delete --exclude .git --exclude .gitignore --exclude deploy/ --exclude __pycache__ --exclude '*.bak' --exclude /sensor/ \
    "$PROJECT_DIR/" "$BUILD_DIR/"

# Only this service: a bare "docker compose up" would also start services that are kept down on purpose
ssh minipc "cd ~/docker && docker compose up -d --build $SERVICE"
# A recreated container may get a new address, which nginx caches; reload only after the config test passes
ssh minipc 'docker exec docker-nginx-1 nginx -t && docker exec docker-nginx-1 nginx -s reload'

# Any HTTP answer will do: not every service serves its root
for attempt in $(seq "$HEALTH_ATTEMPTS"); do
    if curl -s -o /dev/null "$HEALTH_URL"; then
        echo "Up: $HEALTH_URL"
        exit 0
    fi
    sleep 2
done
echo "Not answering after deploy, see: ssh minipc 'cd ~/docker && docker compose logs --tail 100 $SERVICE'" >&2
exit 1
