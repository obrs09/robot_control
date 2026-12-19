"""Run over the saved Pi SSH connection to pair a local browser."""
import json
from pathlib import Path
from urllib.request import Request,urlopen

key = (Path.home()/".config/lighting-console/access.key").read_text().strip()
request = Request("http://127.0.0.1:8780/api/pair-code",data=b"{}",
                  headers={"Authorization":"Bearer "+key,"Content-Type":"application/json"})
with urlopen(request,timeout=4) as response:
    print(json.load(response)["code"])
