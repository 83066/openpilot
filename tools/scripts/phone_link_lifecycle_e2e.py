import argparse,json,os,signal,socket,subprocess,time
from pathlib import Path
p=argparse.ArgumentParser();p.add_argument('--out',type=Path,required=True);a=p.parse_args()
assert Path('/data/params/d/IsOffroad').read_text()=='1'
ids=subprocess.check_output(['pgrep','-fx','openpilot.system.phonelinkd'],text=True).split();assert len(ids)==1
old=int(ids[0]);os.kill(old,signal.SIGTERM);new=[]
for _ in range(60):
 time.sleep(.2)
 r=subprocess.run(['pgrep','-fx','openpilot.system.phonelinkd'],capture_output=True,text=True);new=r.stdout.split()
 if len(new)==1 and int(new[0])!=old:break
assert len(new)==1 and int(new[0])!=old
time.sleep(1)
pub=subprocess.check_output(['pgrep','-f','^avahi-publish-service LanLink-'+socket.gethostname()+' '],text=True).split();assert len(pub)==1
result={'old_pid':old,'new_pid':int(new[0]),'publisher_count':len(pub),'manager_restart_passed':True};a.out.write_text(json.dumps(result,indent=2));print(result)
