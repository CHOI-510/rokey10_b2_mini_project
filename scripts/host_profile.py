#!/usr/bin/env python3
"""Local host CPU/RAM/GPU and interface byte counters; no image subscription."""
import argparse,csv,datetime as dt,socket,subprocess,time,uuid
from pathlib import Path

def cpu():
    try:
        vals=[int(v) for v in Path("/proc/stat").read_text().splitlines()[0].split()[1:]]
        return sum(vals[:8]),vals[3]+vals[4]
    except (OSError,ValueError,IndexError):return None
def memory():
    try:
        m={l.split(":")[0]:int(l.split()[1]) for l in Path("/proc/meminfo").read_text().splitlines() if ":" in l}
        return m["MemTotal"]*1024,m["MemAvailable"]*1024
    except (OSError,ValueError,KeyError):return (None,None)
def network(interface):
    if not interface:return (None,None)
    try:return tuple(int((Path("/sys/class/net")/interface/"statistics"/s).read_text()) for s in ("rx_bytes","tx_bytes"))
    except OSError:return (None,None)
def gpu():
    try:
        s=subprocess.check_output(["nvidia-smi","--query-gpu=index,utilization.gpu,memory.used,memory.total,temperature.gpu","--format=csv,noheader,nounits"],text=True,stderr=subprocess.DEVNULL,timeout=2)
        return " | ".join(l.strip() for l in s.splitlines())
    except (OSError,subprocess.SubprocessError):return ""
def main():
    p=argparse.ArgumentParser();p.add_argument("--label",required=True);p.add_argument("--interface");p.add_argument("--duration",type=float,default=60);p.add_argument("--interval",type=float,default=1.);p.add_argument("--output",type=Path,default=Path("experiments/host_profiles"));a=p.parse_args()
    if a.interval<=0 or a.duration<=0:p.error("positive duration and interval required")
    if a.interface and ("/" in a.interface or a.interface in (".","..")):p.error("invalid interface name")
    import re
    label=re.sub(r"[^a-zA-Z0-9_.-]+","_",a.label)
    a.output.mkdir(parents=True,exist_ok=True)
    path=a.output/(dt.datetime.now(dt.timezone.utc).strftime("%Y%m%dT%H%M%S")+"_"+socket.gethostname()+"_"+label+"_"+uuid.uuid4().hex[:6]+".csv")
    print(path.resolve());start=time.monotonic();prev_cpu=cpu();prev_net=network(a.interface);prev_time=start
    with path.open("w",newline="",buffering=1) as f:
        w=csv.writer(f);w.writerow(("utc","elapsed_s","host","label","interface","cpu_percent","ram_total_bytes","ram_available_bytes","nic_rx_mbps","nic_tx_mbps","gpu_index_util_memused_mib_memtotal_mib_temp_c"))
        try:
            while time.monotonic()-start<a.duration:
                time.sleep(a.interval)
                n=time.monotonic();c=cpu();net=network(a.interface);mem=memory();elapsed=n-prev_time
                percent=None
                if c and prev_cpu and c[0]>prev_cpu[0]:percent=100*(1-(c[1]-prev_cpu[1])/(c[0]-prev_cpu[0]))
                rates=[(v-p)*8/elapsed/1e6 if v is not None and p is not None and v>=p else None for v,p in zip(net,prev_net)]
                w.writerow((dt.datetime.now(dt.timezone.utc).isoformat(),n-start,socket.gethostname(),a.label,a.interface,percent,*mem,*rates,gpu()))
                prev_cpu=c;prev_net=net;prev_time=n
        except KeyboardInterrupt:pass
if __name__=="__main__":main()
