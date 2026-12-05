"""Execute the production C controller as real Cortex-M4F instructions.

Unicorn is an instruction-set emulator, NOT a TM4C cycle-accurate/peripheral
simulator. All RAM/flash mappings match the MCU capacities. Instruction counts
are converted to an explicitly assumed 4-cycles/instruction budget at 80 MHz;
4 ms I2C + 0.8 ms IRQ/transport reserve is added by the evaluator. This estimate
must be replaced by DWT/GPIO WCET measurements on the physical target.
"""
from __future__ import annotations
from collections import defaultdict
from pathlib import Path
import struct
from elftools.elf.elffile import ELFFile
from unicorn import Uc, UC_ARCH_ARM, UC_MODE_THUMB, UC_MODE_MCLASS, UC_HOOK_BLOCK
from unicorn.arm_const import (UC_CPU_ARM_CORTEX_M4, UC_ARM_REG_R0,UC_ARM_REG_R1,
    UC_ARM_REG_R2,UC_ARM_REG_R3,UC_ARM_REG_SP,UC_ARM_REG_LR,UC_ARM_REG_XPSR,
    UC_ARM_REG_C1_C0_2,UC_ARM_REG_FPEXC,UC_ARM_REG_S0,UC_ARM_REG_PC)
from capstone import Cs,CS_ARCH_ARM,CS_MODE_THUMB,CS_MODE_MCLASS

NAV=Path(__file__).resolve().parents[1]

class ArmController:
    """The .lib interface intentionally mirrors the native ctypes bridge."""
    FLASH=256*1024;RAM=32*1024;RAM_BASE=0x20000000
    RETURN=0x3fff0;SCRATCH=0x20006000;STACK=0x20008000
    def __init__(self):
        self.uc=Uc(UC_ARCH_ARM,UC_MODE_THUMB|UC_MODE_MCLASS)
        self.uc.ctl_set_cpu_model(UC_CPU_ARM_CORTEX_M4)
        self.uc.mem_map(0,self.FLASH);self.uc.mem_map(self.RAM_BASE,self.RAM)
        self.uc.mem_map(0xe000e000,0x2000)
        self.uc.mem_write(self.RAM_BASE,b'\xa5'*self.RAM)
        self.symbols={}
        with (NAV/'build/arm_core.elf').open('rb') as f:
            elf=ELFFile(f)
            for seg in elf.iter_segments():
                if seg['p_type']!='PT_LOAD':continue
                address=int(seg['p_vaddr']);data=seg.data()
                self.uc.mem_write(address,data)
                if seg['p_memsz']>len(data):self.uc.mem_write(address+len(data),b'\x00'*(seg['p_memsz']-len(data)))
            for symbol in elf.get_section_by_name('.symtab').iter_symbols():
                self.symbols[symbol.name]=int(symbol['st_value'])
        self.uc.reg_write(UC_ARM_REG_SP,self.STACK)
        self.uc.reg_write(UC_ARM_REG_XPSR,0x01000000)
        self.uc.reg_write(UC_ARM_REG_C1_C0_2,0x00f00000)
        self.uc.reg_write(UC_ARM_REG_FPEXC,0x40000000)
        self.uc.mem_write(0xe000ed88,struct.pack('<I',0x00f00000))
        self.dis=Cs(CS_ARCH_ARM,CS_MODE_THUMB|CS_MODE_MCLASS)
        self.cache={};self.instructions=0;self.max_stack_bytes=0
        self.calls=defaultdict(int);self.max_instructions=defaultdict(int)
        self.total_instructions=0;self.loop_instructions=0
        self.uc.hook_add(UC_HOOK_BLOCK,self._block)
        self.lib=self
        self.sim_reset()
    def _block(self,uc,address,size,data):
        key=(address,size)
        n=self.cache.get(key)
        if n is None:
            n=sum(1 for _ in self.dis.disasm_lite(bytes(uc.mem_read(address,size)),address));self.cache[key]=n
        self.instructions+=n
        if self.instructions>500000:raise RuntimeError('ARM function instruction budget exceeded')
    def _call(self,name,args=(),fp=None):
        for reg,value in zip((UC_ARM_REG_R0,UC_ARM_REG_R1,UC_ARM_REG_R2,UC_ARM_REG_R3),args):self.uc.reg_write(reg,int(value)&0xffffffff)
        if fp is not None:self.uc.reg_write(UC_ARM_REG_S0,struct.unpack('<I',struct.pack('<f',fp))[0])
        self.uc.reg_write(UC_ARM_REG_SP,self.STACK);self.uc.reg_write(UC_ARM_REG_LR,self.RETURN|1)
        self.instructions=0
        self.uc.emu_start(self.symbols[name]|1,self.RETURN,count=500000)
        if (self.uc.reg_read(UC_ARM_REG_PC)&~1)!=self.RETURN:
            raise RuntimeError('ARM function did not return within its instruction budget: '+name)
        self.calls[name]+=1;self.max_instructions[name]=max(self.max_instructions[name],self.instructions)
        self.total_instructions+=self.instructions;self.loop_instructions+=self.instructions
        return self.uc.reg_read(UC_ARM_REG_R0)
    def sim_reset(self):return self._call('sim_reset')
    def sim_feedback(self,now,left,right,gyro,valid):return self._call('sim_feedback',(now,left,right,valid),float(gyro))
    def sim_tick(self,now,button):return self._call('sim_tick',(now,button))
    def sim_range(self,now,mm):return self._call('sim_range',(now,mm))
    def sim_trigger(self):return self._call('sim_trigger')
    def sim_output(self,index):
        n=self._call('sim_output',(index,));return n if n<0x80000000 else n-0x100000000
    def sim_command(self,line,now):
        if len(line)>128:raise ValueError('command too long')
        self.uc.mem_write(self.SCRATCH,bytes(line)+b'\x00')
        return self._call('sim_command',(self.SCRATCH,now))
    def sim_reply(self,seq):
        p=self._call('sim_reply',(seq,))
        return bytes(self.uc.mem_read(p,896)).split(b'\x00',1)[0]
    def output(self,i):return self.sim_output(i)
    def request(self,command,seq,now):
        if not self.sim_command(f'{seq} N {command}'.encode(),now):raise AssertionError('bad generated request')
    def reply(self,seq):return self.sim_reply(seq).decode().strip()
    def budget_ms(self):
        # Conversion is a conservative engineering assumption, not a verified bound.
        n=self.loop_instructions;self.loop_instructions=0
        return n*4/80000+4.0+0.8
    def metrics(self):
        stack=bytes(self.uc.mem_read(self.STACK-4096,4096))
        dirty=next((i for i,v in enumerate(stack) if v!=0xa5),4096)
        self.max_stack_bytes=4096-dirty
        return {'engine':'Unicorn Cortex-M4F','mapped_flash_bytes':self.FLASH,'mapped_sram_bytes':self.RAM,
                'instruction_count':self.total_instructions,'max_instructions_per_call':dict(self.max_instructions),
                'observed_stack_bytes':self.max_stack_bytes,'assumed_cycles_per_instruction':4,
                'assumed_clock_hz':80000000,'per_tick_io_reserve_ms':4.8,'cycle_accurate':False}

if __name__=='__main__':
    c=ArmController()
    for t in range(0,1300,10):
        c.sim_feedback(t,0,0,0.0,1);c.sim_tick(t,0)
        if c.sim_trigger():c.sim_range(t,2000)
    print(c.reply(0));print(c.metrics())
