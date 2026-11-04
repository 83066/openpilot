import argparse,json,os,signal,socket,subprocess,time
from pathlib import Path
p=argparse.ArgumentParser();p.add_argument('--out',type=Path,required=True);a=p.parse_args()
assert Path('/data/params/d/IsOffroad').read_text()=='1'
def pids(pattern):return subprocess.run(['pgrep','-f',pattern],capture_output=True,text=True).stdout.split()
parent='^openpilot.system.phonelinkd$';publisher='^avahi-publish-service LanLink-'+socket.gethostname()+' '
old=pids(parent);subprocess.run(['sudo','systemctl','stop','comma.service'],check=True)
if subprocess.run(['tmux','has-session','-t','comma'],capture_output=True).returncode==0:subprocess.run(['tmux','kill-session','-t','comma'],check=True)
for _ in range(100):
 if not pids(parent) and not pids(publisher):break
 time.sleep(.1)
assert not pids(parent) and not pids(publisher)
subprocess.run(['sudo','systemctl','start','comma.service'],check=True)
for _ in range(150):
 new=pids(parent);pub=pids(publisher)
 if len(new)==len(pub)==1:break
 time.sleep(.2)
assert len(new)==len(pub)==1
assert Path('/data/params/d/IsOffroad').read_text()=='1'
restarted_from=int(new[0]);os.kill(restarted_from,signal.SIGTERM)
for _ in range(100):
 time.sleep(.2);new=pids(parent);pub=pids(publisher)
 if len(new)==len(pub)==1 and int(new[0])!=restarted_from:break
assert len(new)==len(pub)==1 and int(new[0])!=restarted_from
result={'old_pids':old,'new_pid':int(new[0]),'publisher_count':len(pub),'clean_manager_stop_start_passed':True,'crash_restart_passed':True};a.out.write_text(json.dumps(result,indent=2));print(result)
