/* SPDX-License-Identifier: Apache-2.0
 * Copyright 2026 Qiang Liu
 * rfsoc_ue_irqaff.h: Sets the CPU of the fabric's interrupt.
 */
/* rfsoc_ue_irqaff.h --: the fabric IRQ's CPU for the ring transport.
 *
 * Why: rt_iso.sh puts EVERY IRQ on CPU 0, where iperf3 / ping (U20UE_TRAFFIC_CPUS 0), sysmon, v0prof, eth0 and mmc0
 * also run. <= 0.93 ms for the whole run before 22 ms before iperf3's TCP DL leg exited on CPU 0. Moving the IRQ to
 * the ring thread's own CPU makes the wake local (no IPI) and independent of what CPU 0 does.
 *
 * irqaff_find(root, uio_path)        the IRQ number of the uio device: the /proc/interrupts line whose LAST field is
 *   the device's name (/sys/class/uio/<uioN>/name); -1 if not found irqaff_get(root, irq, buf, n)
 *   /proc/irq/<irq>/smp_affinity_list into buf (newline stripped); 0 ok irqaff_set(root, irq, list)        write
 *   list, read it back; 0 = read back equal */
#ifndef RFSOC_UE_IRQAFF_H
#define RFSOC_UE_IRQAFF_H
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

static int irqaff_find(const char *root, const char *uio_path)
{
  const char *b = strrchr(uio_path, '/');
  b = b ? b + 1 : uio_path;
  if (strncmp(b, "uio", 3))
    return -1;
  char p[512], name[128] = {0};
  snprintf(p, sizeof p, "%s/sys/class/uio/%s/name", root, b);
  FILE *f = fopen(p, "r");
  if (!f)
    return -1;
  if (!fgets(name, sizeof name, f))
    name[0] = 0;
  fclose(f);
  name[strcspn(name, "\r\n")] = 0;
  if (!name[0])
    return -1;
  snprintf(p, sizeof p, "%s/proc/interrupts", root);
  if (!(f = fopen(p, "r")))
    return -1;
  char line[1024];
  int irq = -1;
  while (irq < 0 && fgets(line, sizeof line, f)) {
    line[strcspn(line, "\r\n")] = 0;
    char *e = line + strlen(line);
    while (e > line && e[-1] == ' ')
      *--e = 0;
    const char *last = strrchr(line, ' ');
    last = last ? last + 1 : line;
    if (strcmp(last, name))
      continue;
    char *q = line;
    while (*q == ' ')
      q++;
    char *end;
    const long v = strtol(q, &end, 10);
    if (end != q && *end == ':')
      irq = (int)v;
  }
  fclose(f);
  return irq;
}
static int irqaff_get(const char *root, int irq, char *buf, int n)
{
  char p[256];
  snprintf(p, sizeof p, "%s/proc/irq/%d/smp_affinity_list", root, irq);
  FILE *f = fopen(p, "r");
  if (!f)
    return -1;
  const int ok = fgets(buf, n, f) != NULL;
  fclose(f);
  if (!ok)
    return -1;
  buf[strcspn(buf, "\r\n")] = 0;
  return 0;
}
static int irqaff_set(const char *root, int irq, const char *list)
{
  char p[256], rb[64];
  snprintf(p, sizeof p, "%s/proc/irq/%d/smp_affinity_list", root, irq);
  FILE *f = fopen(p, "w");
  if (!f)
    return -1;
  const int w = fprintf(f, "%s\n", list) > 0;
  if (fclose(f) || !w)
    return -1;
  if (irqaff_get(root, irq, rb, sizeof rb))
    return -1;
  return strcmp(rb, list) ? -1 : 0;
}
#endif
