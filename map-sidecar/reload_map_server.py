import json,urllib.request,subprocess,os,signal
from pathlib import Path
root=Path(r'C:\hjy\environment\map-sidecar')
(root/'data'/'before-uhd-server-upgrade.json').write_bytes(urllib.request.urlopen('http://127.0.0.1:8765/api/export').read())
for line in subprocess.check_output(['netstat','-ano','-p','tcp'],text=True).splitlines():
 p=line.split()
 if len(p)==5 and p[1]=='127.0.0.1:8765' and p[3]=='LISTENING':os.kill(int(p[4]),signal.SIGTERM);break
