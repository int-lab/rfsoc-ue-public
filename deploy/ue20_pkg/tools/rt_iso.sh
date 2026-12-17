#!/bin/bash
# rt_iso.sh save|apply|restore|show - keeps CPUs 2 and 3 free for the UE's real-time threads: moves interrupts, work queues and all other tasks to CPUs 0 and 1.
# Run as root. Fully reversible: save first, restore puts every mask back. State in /dev/shm/rtlat/orig.
D=/dev/shm/rtlat/orig; mkdir -p $D
case "$1" in
save)
  [ -s $D/irq.txt ] && { echo "already saved"; exit 1; }
  for i in /proc/irq/[0-9]*; do echo "$(basename $i) $(cat $i/smp_affinity)"; done > $D/irq.txt
  cat /sys/devices/virtual/workqueue/cpumask > $D/wq.txt
  for s in /proc/[0-9]*/task/[0-9]*/status; do t=${s%/status}; t=${t##*/}; m=$(awk '/^Cpus_allowed:/{print $2}' $s 2>/dev/null); [ -n "$m" ] && echo "$t $m"; done > $D/tid.txt
  echo "saved: $(wc -l < $D/irq.txt) irqs, wq $(cat $D/wq.txt), $(wc -l < $D/tid.txt) tids; masks: $(awk '{print $2}' $D/tid.txt | sort | uniq -c | tr '\n' ' ')";;
apply)
  ok=0; bad=""; for i in /proc/irq/[0-9]*; do echo 1 > $i/smp_affinity 2>/dev/null && ok=$((ok+1)) || bad="$bad $(basename $i)"; done
  echo "irq -> CPU0: $ok ok; not settable:$bad"
  echo 3 > /sys/devices/virtual/workqueue/cpumask; echo "wq cpumask $(cat /sys/devices/virtual/workqueue/cpumask)"
  ok=0; no=0; for s in /proc/[0-9]*/task/[0-9]*; do t=${s##*/}; taskset -p 3 $t >/dev/null 2>&1 && ok=$((ok+1)) || no=$((no+1)); done
  echo "tasks -> CPUs 0-1: $ok moved, $no not settable (per-CPU kthreads)";;
restore)
  while read i m; do [ -e /proc/irq/$i/smp_affinity ] && echo $m > /proc/irq/$i/smp_affinity 2>/dev/null; done < $D/irq.txt
  cat $D/wq.txt > /sys/devices/virtual/workqueue/cpumask
  declare -A O; while read t m; do O[$t]=$m; done < $D/tid.txt
  r=0; nw=0; for s in /proc/[0-9]*/task/[0-9]*; do t=${s##*/}; if [ -n "${O[$t]}" ]; then taskset -p ${O[$t]} $t >/dev/null 2>&1 && r=$((r+1));
    else m=$(awk '/^Cpus_allowed:/{print $2}' $s/status 2>/dev/null); [ "$m" = "3" ] && taskset -p f $t >/dev/null 2>&1 && nw=$((nw+1)); fi; done
  echo "restored: irqs, wq $(cat /sys/devices/virtual/workqueue/cpumask), $r recorded tids, $nw new tids 3->f";;
show)
  echo "wq $(cat /sys/devices/virtual/workqueue/cpumask)"; echo -n "irq masks: "; for i in /proc/irq/[0-9]*; do cat $i/smp_affinity; done | sort | uniq -c | tr '\n' ' '; echo
  echo -n "tid masks: "; for s in /proc/[0-9]*/task/[0-9]*/status; do awk '/^Cpus_allowed:/{print $2}' $s 2>/dev/null; done | sort | uniq -c | tr '\n' ' '; echo
  if [ -s $D/irq.txt ]; then d=0; while read i m; do [ -e /proc/irq/$i/smp_affinity ] && [ "$(cat /proc/irq/$i/smp_affinity)" != "$m" ] && d=$((d+1)); done < $D/irq.txt; echo "irqs differing from saved: $d"; fi;;
esac
