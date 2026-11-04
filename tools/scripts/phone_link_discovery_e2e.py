import argparse,ipaddress,json,re,socket,subprocess,time
from pathlib import Path
p=argparse.ArgumentParser();p.add_argument('--serial',required=True);p.add_argument('--host',required=True);p.add_argument('--out',type=Path,required=True);a=p.parse_args();a.out.mkdir(exist_ok=False)
assert re.fullmatch(r'[A-Za-z0-9:_-]+',a.serial);a.host=str(ipaddress.IPv4Address(a.host))
ssh=['ssh','-o','BatchMode=yes','-o','ConnectTimeout=8','-o','HostKeyAlias=172.16.1.210','-o',f'ProxyCommand=adb -s {a.serial} shell -T nc -w 60 %h %p','comma@'+a.host]
def remote(c):return subprocess.check_output(ssh+[c],timeout=30,text=True)
def adb(*args):return subprocess.check_output(['adb','-s',a.serial,*args],timeout=30,text=True)
r={'passed':False,'scope':'offroad real C3 HTTP/mDNS and native default-model V4 listener; no inference frame or control'};port=None
try:
 result=remote('/usr/local/venv/bin/python3 -c \'import urllib.request,json,urllib.error;v={};v["root"]=json.load(urllib.request.urlopen("http://127.0.0.1:8088/",timeout=3));\nfor path,method in [("/missing","GET"),("/","POST")]:\n try:urllib.request.urlopen(urllib.request.Request("http://127.0.0.1:8088"+path,method=method),timeout=3);raise AssertionError("unexpected accepted request")\n except urllib.error.HTTPError as e:v[method+path]=e.code\nprint(json.dumps(v))\'')
 data=json.loads(result);assert data['root']['service']=='phone-inference-link' and data['GET/missing']==404 and data['POST/'] in (405,501);r['http']=data
 mdns=remote('avahi-browse -prt _lanlink._tcp');(a.out/'mdns.txt').write_text(mdns);assert '_lanlink._tcp' in mdns and ';8088;' in mdns
 port=adb('forward','tcp:0','tcp:7070').strip();deadline=time.monotonic()+60
 while True:
  try:
   with socket.create_connection(('127.0.0.1',int(port)),timeout=3) as s:
    hello=b''
    while len(hello)<48:
     chunk=s.recv(48-len(hello));assert chunk;hello+=chunk
    assert hello[:6]==b'BGM1\x04\x01';(a.out/'hello.bin').write_bytes(hello);break
  except (OSError,AssertionError):
   if time.monotonic()>deadline:raise
   time.sleep(.5)
 r.update(passed=True,v4_listener=True)
finally:
 if port:adb('forward','--remove','tcp:'+port)
 (a.out/'RESULT.json').write_text(json.dumps(r,indent=2)+'\n')
