import json
import urllib.error
import urllib.request

base = "http://127.0.0.1:11492/api/v1"
print("gate", json.load(urllib.request.urlopen(base + "/version", timeout=5)))
try:
    print("app layers", json.load(urllib.request.urlopen(base + "/apps/layers", timeout=5)))
except urllib.error.HTTPError as e:
    print("no app sessions in this gate (HTTP %d)" % e.code)
