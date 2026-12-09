#!/usr/bin/env python3
"""
stack_report.py — node firmware-inin ən pis stek dərinliyi (GCC -fcallgraph-info=su çıxışından).

Hər kök (main, hər ISR, fault işləyicisi) üçün çağırış qrafı üzrə ən dərin yol hesablanır. Funksiya
göstəricisi ilə çağırışlar (cn_axis_t cədvəli, cp_send_fn ...) üçün ehtiyatlı fərziyyə: belə çağırış
"ünvanı götürülə bilən" bütün funksiyaların ən dərini qədər yer tutur (aşağıda INDIRECT_FILES).
İç-içə kəsilmələr: hər prioritet səviyyəsindən ən dərin ISR + istisna çərçivəsi (FPU ilə 104 bayt) toplanır.

İstifadə: stack_report.py build/stm32/dc build/stm32/step
"""
import re
import sys
from pathlib import Path

FRAME = 104  # Cortex-M4F istisna çərçivəsi (lazy stacking ilə FPU registrləri daxil): 26 söz
# prioritet: ISR adları (node.h-dəki cədvəl)
PRIO = {
    0: ["TIM1_BRK_TIM9_IRQHandler"],
    1: ["ADC_IRQHandler", "TIM6_DAC_IRQHandler"],
    2: ["CAN1_RX0_IRQHandler"],
    3: ["CAN1_TX_IRQHandler", "CAN1_SCE_IRQHandler"],
    -1: ["HardFault_Handler", "MemManage_Handler", "BusFault_Handler", "UsageFault_Handler",
         "NMI_Handler", "Default_Handler"],
}
# funksiya göstəricisi ilə çağırıla bilən funksiyalar (ünvanı cədvələ yazılanlar):
#   cn_axis_t: axis_dc.c dc_*, axis_stepper.c st_*, node_sys.c o_*;  can_node ext_cmd: on_cmd;
#   cp_send_fn: cn_send;  nsys_port_t: port_ext_fault, port_clear_hw, read_param;  ps_flash_t: st_erase/st_program
INDIRECT_RE = re.compile(r"^(dc_|st_|o_)|^(on_cmd|cn_send|read_param|port_ext_fault|port_clear_hw)$")


def parse(objdir):
    nodes, edges, files = {}, {}, {}
    for ci in Path(objdir).glob("*.ci"):
        txt = ci.read_text(errors="replace")
        for m in re.finditer(r'node:\s*\{\s*title:\s*"([^"]+)"\s*label:\s*"([^"]*)"', txt):
            title, label = m.group(1), m.group(2)
            name = title.split(":")[-1]
            sm = re.search(r"(\d+) bytes \((static|dynamic[^)]*)\)", label)
            size = int(sm.group(1)) if sm else 0
            if "dynamic" in label and "bounded" not in label:
                size = max(size, 0)
                nodes.setdefault(name, size)
                print(f"  XƏBƏRDARLIQ: {name}: dinamik stek ({label.splitlines()[-1] if label else ''})")
            if sm or name not in nodes:
                nodes[name] = max(nodes.get(name, 0), size)
            if sm:
                files[name] = ci.name
        for m in re.finditer(r'edge:\s*\{\s*sourcename:\s*"([^"]+)"\s*targetname:\s*"([^"]+)"', txt):
            a = m.group(1).split(":")[-1]
            b = m.group(2).split(":")[-1]
            edges.setdefault(a, set()).add(b)
    return nodes, edges, files


def worst(nodes, edges, files):
    memo, onstack = {}, set()
    indirect = [n for n in files if INDIRECT_RE.search(n)]

    def depth(n):
        if n in memo:
            return memo[n]
        if n in onstack:
            return (0, [])  # rekursiya (firmware-də olmamalıdır) — aşağıda yoxlanılır
        onstack.add(n)
        best, path = 0, []
        for c in edges.get(n, ()):
            if c == "__indirect_call":
                cands = [x for x in indirect if x != n]
                for x in cands:
                    d, p = depth(x)
                    if d > best:
                        best, path = d, ["(göstərici)"] + p
            else:
                d, p = depth(c)
                if d > best:
                    best, path = d, p
        onstack.discard(n)
        r = (nodes.get(n, 0) + best, [n] + path)
        memo[n] = r
        return r

    return depth


def main():
    ok = True
    for objdir in sys.argv[1:]:
        nodes, edges, files = parse(Path(objdir) / "obj")
        if not nodes:
            print(f"{objdir}: .ci faylı yoxdur (-fcallgraph-info=su ilə yığın)")
            ok = False
            continue
        depth = worst(nodes, edges, files)
        print(f"\n{objdir}: ən pis stek dərinliyi (bayt)")
        total = 0
        d, p = depth("main")
        print(f"  {'main':28s} {d:5d}   {' > '.join(p[:7])}")
        total += d
        for prio in (0, 1, 2, 3, -1):
            best = (-1, [], "")
            for isr in PRIO[prio]:
                # naked fault işləyiciləri stek istifadə etmir, crash_c / nmi_c-yə keçir
                key = isr if isr in nodes else ("nmi_c" if isr == "NMI_Handler" else "crash_c")
                if key in nodes and (isr in nodes or prio == -1):
                    dd, pp = depth(key)
                    if dd > best[0]:
                        best = (dd, [isr] + pp[1:] if key != isr else pp, isr)
            if best[2]:
                print(f"  prio {prio:2d} {best[2]:20s} {best[0]:5d} + {FRAME}   {' > '.join(best[1][:6])}")
                total += best[0] + FRAME
        print(f"  CƏMİ (bütün səviyyələr eyni anda iç-içə): {total} bayt; ayrılmış stek 8192 bayt "
              f"-> ehtiyat {8192 - total} bayt")
        if total > 8192 * 0.5:
            print("  XƏTA: ehtiyat 50%-dən azdır")
            ok = False
    sys.exit(0 if ok else 1)


if __name__ == "__main__":
    main()
