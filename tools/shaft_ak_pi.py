"""External AK128MC106 reference and AK512MPS512 native DSP PI selection."""
from hashlib import sha256
import json
from pathlib import Path
import re
import subprocess
from shaft_motor import ROOT, require

PIN = '8f019764f96f3ec185b5e0126bd7ab13dba8db53ed17195460f6d5005e38e20b'


def project(root):
    p = root.resolve()/'zsmt-reference-actblf02-mclv48v300w-33ak128.X'
    h = sha256()
    for f in sorted(y for y in p.rglob('*') if y.is_file()):
        h.update(f.relative_to(p).as_posix().encode()+b'\0'+sha256(f.read_bytes()).digest())
    require(h.hexdigest()==PIN,'need pristine motorBench 2.56.0 AK128MC106 reference')
    m = p/'mcc_generated_files/motorBench'
    meta = json.loads((m/'aux-files/report.json').read_text())['metadata']
    require((meta['version'],meta['commit'])==('R9/RC32','132904'),'unexpected AK release')
    return p,m


def includes(m):
    return ['-I'+str(x) for x in (m.parent,m,m/'library/mc-library',m/'library/x2cscope')]


def pi_inputs(root):
    _,m = project(root)
    # sat_PI.c uses exactly three HAL operations. Bind to the official dsPIC33A
    # system header, excluding all MC106 board registers and peripheral HAL.
    flags = includes(m)+['-include','system/system.h','-DMCAF_HAL_H',
        '-DHAL_CORCON_RegisterValue_Get=SYSTEM_CORCONRegisterValueGet',
        '-DHAL_CORCON_RegisterValue_Set=SYSTEM_CORCONRegisterValueSet',
        '-DHAL_CORCON_Initialize()=SYSTEM_CORCONModeOperatingSet(CORCON_MODE_ENABLEALLSATNORMAL_ROUNDBIASED)']
    headers = [m.parent/'system/system.h',m.parent/'system/system_types.h'] + [
        m/n for n in ('sat_PI.h','sat_PI_types.h','parameters/sat_PI_params.h','util.h',
                      'util_types.h','util_dspic_32bit.h','library/mc-library/motor_control_types.h')]
    return m/'sat_PI.c', flags, headers


# No masked immediates or address normalization. Pinned from the original
# AK128MC106 project linked on XC-DSC 4.00 with MC_DFP 1.5.263.
EXPECTED = {
    1:(228,'5a474bf653de67d7e9b6024e21341dea317a6c8aa8a8d8a688e70a4a892e1a2b'),
    3:(236,'51f58b10f0c8a0f88e2c729a7ab2bd4ffafa0c101adc44d0d544ab07e01ea89c')
}


def check_body(body,opt):
    require((len(body),sha256(body).hexdigest())==EXPECTED[opt],
            'PI machine code differs from the AK128MC106 reference')


def linked_pi(elf,opt):
    from elftools.elf.elffile import ELFFile
    with elf.open('rb') as stream:
        image = ELFFile(stream)
        syms = image.get_section_by_name('.symtab').get_symbol_by_name('_MCAF_ControllerPIUpdate')
        # A second, zero-size NOTYPE alias may have the same name.
        sym, = [s for s in syms if s['st_info']['type']=='STT_FUNC']
        pc,n = sym['st_value'],sym['st_size']
        section = image.get_section(sym['st_shndx'])
        start = pc-section['sh_addr']
        require(section['sh_flags'] & 4 and 0<=start<=section['sh_size']-n,'PI section')
        body = section.data()[start:start+n]
        seg, = [p for p in image.iter_segments() if p['p_type']=='PT_LOAD' and
                p['p_flags'] & 1 and 0<=pc-p['p_vaddr']<=p['p_filesz']-n]
        i = pc-seg['p_vaddr']
        require(body==seg.data()[i:i+n],'PI load mismatch')
        check_body(body,opt)
        return pc,body


def verify_dsp(compiler,pack,elf,opt):
    from twincat_lab import hex_window
    entry,body = linked_pi(elf,opt)
    require(body==hex_window(elf.with_suffix('.hex').read_bytes(),entry,len(body)),
            'PI HEX mismatch')
    tool = compiler.with_name('xc-dsc-objdump'+compiler.suffix)
    dis = subprocess.check_output([str(tool),'-mdfp='+str(pack),'-dz',str(elf)],text=True)
    name = '_MCAF_ControllerPIUpdate'
    hit = re.search(r'^([0-9a-f]+) <'+name+r'>:\n(.*?)(?=^\w+ <[^.]|^Disassembly of section|\Z)',dis,re.M|re.S)
    require(hit is not None,'missing MCAF PI')
    pc = int(hit[1],16)
    require(pc==entry,'PI disassembly address')
    calls = re.findall(r'\b(?:rcall|call|goto|bra)\s+0x'+format(pc,'x')+r' <'+name+'>',dis)
    require(calls,'missing DSP PI call')
    ops = {op:len(re.findall(r'\s'+re.escape(op)+r'\s',hit[2]))
           for op in ('mpy.w','msc.w','sacr.w','sac.l','sftac.l','lac.l')}
    require(min(ops.values()) and ops['mpy.w']>=2,'unexpected DSP instruction selection')
    return dict(pc=pc, size=len(body), sha256=sha256(body).hexdigest(), calls=len(calls),opcodes=ops,source_tree=PIN,profile='R9/RC32 PI only')
