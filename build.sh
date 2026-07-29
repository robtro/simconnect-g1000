#!/bin/sh
# Cross-compile the Windows bridge from any platform. No CGO, no dependencies —
# the result is a single .exe that runs on a stock Windows install.
set -e
cd "$(dirname "$0")"
GOOS=windows GOARCH=amd64 CGO_ENABLED=0 go build -ldflags="-s -w" -o g1000-bridge.exe .
echo "built $(ls -lh g1000-bridge.exe | awk '{print $5}')  g1000-bridge.exe"
