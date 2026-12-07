"""Cortex-M4F ISA replay of production car_feedback + car_tick.
Reuse the project's audited Unicorn runner (32 KiB SRAM/256 KiB flash mappings).
Instruction-based timing at 80 MHz is an assumption, NOT a measured cycle WCET.
"""
from __future__ import annotations
import csv,importlib.util,json,subprocess,sys
from pathlib import Path
import numpy as np
ROOT=Path(__file__).resolve().parents[2]
BUILD=ROOT/'fusion/build';BUILD.mkdir(parents=True,exist_ok=True)

def main():
    flags=['-std=c11','-Os','-Wall','-Wextra','-Werror','-mcpu=cortex-m4','-mthumb','-mfloat-abi=hard','-mfpu=fpv4-sp-d16','-ffunction-sections','-fdata-sections','-fstack-usage','-I'+str(ROOT/'patrol/firmware')]
    objects=[]
    for source,name in [(ROOT/'patrol/firmware/control.c','control'),(ROOT/'fusion/tests/arm_bridge.c','bridge')]:
        obj=BUILD/(name+'.o');subprocess.run(['arm-none-eabi-gcc',*flags,'-c',str(source),'-o',str(obj)],check=True);objects.append(str(obj))
    subprocess.run(['arm-none-eabi-gcc',*flags,*objects,'-nostartfiles','--specs=nosys.specs','-T',str(ROOT/'fusion/tests/arm.ld'),'-Wl,--gc-sections','-Wl,-u,sim_reset,-u,sim_duty,-u,sim_feedback,-u,sim_observe,-u,sim_tick,-u,sim_output','-lm','-o',str(BUILD/'arm_core.elf')],check=True)
    size=subprocess.check_output(['arm-none-eabi-size','-A',str(BUILD/'arm_core.elf')],text=True);(ROOT/'fusion/results/arm_sections.txt').write_text(size)
    spec=importlib.util.spec_from_file_location('existing_arm_engine',ROOT/'map_nav/tests/arm_engine.py')
    module=importlib.util.module_from_spec(spec);spec.loader.exec_module(module);module.NAV=ROOT/'fusion'
    results=[]
    for scene in ['room','staggered','corner','corridor','oblique']:
        cpu=module.ArmController();counts=[]
        for row in csv.DictReader((ROOT/'fusion/results'/(scene+'_mcu.csv')).open()):
            now,left,right=[int(row[k]) for k in ['ms','left','right']]
            cpu.loop_instructions=0
            cpu._call('sim_duty',(int(row['duty_left']),int(row['duty_right'])))
            cpu.sim_feedback(now,left,right,float(row['gyro_deg']),1)
            if now%150==0:cpu._call('sim_observe',(now,))
            cpu.sim_tick(now,0)
            counts.append(cpu.loop_instructions)
        stat=cpu.metrics();stat.update(scene=scene,ticks=len(counts),p95_instructions=float(np.percentile(counts,95)),max_tick_instructions=max(counts),
            estimate_max_ms_4cpi=max(counts)*4/80000+4.8,estimate_max_ms_10cpi=max(counts)*10/80000+4.8,
            scope='C feedback + control; constant 2 m sonar for CPU-path exercise; no UART/I2C peripheral emulation',
            real_time_guarantee=False)
        assert stat['observed_stack_bytes']<4096
        results.append(stat);print(stat)
    (ROOT/'fusion/results/arm_budget.json').write_text(json.dumps(results,indent=2))
if __name__=='__main__':main()
