from pathlib import Path
import xml.etree.ElementTree as ET
import subprocess as sp,os,struct
root=Path(__file__).resolve().parent
os.chdir(root)
for profile in ('BlueWhite',):
    p=Path('Project')
    tree=ET.parse(p/'STM32F407.uvprojx')
    inc=['-I'+os.path.normpath(p/i) for i in tree.findtext('.//Cads/VariousControls/IncludePath').split(';')]
    src=[os.path.normpath(p/i.text.replace('\\arm\\startup','\\SW4STM32\\startup')) for i in tree.iter('FilePath') if i.text.endswith(('.c','.s'))]
    out=Path('Firmware')
    out.mkdir(exist_ok=True)
    base=str(out/profile)
    sp.run(['arm-none-eabi-gcc','-mcpu=cortex-m4','-mthumb','-mfpu=fpv4-sp-d16','-mfloat-abi=hard','-Os','-D__align(n)=__attribute__((aligned(n)))','-std=gnu11','-ffunction-sections','-fdata-sections','-fno-strict-aliasing','-DUSE_STDPERIPH_DRIVER','-DSTM32F40_41xxx',*inc,*src,'syscalls.c','-Tf407.ld','--specs=nano.specs','--specs=nosys.specs','-Wl,--gc-sections','-lm','-o',base+'.elf'],check=True)
    sp.run(['arm-none-eabi-size',base+'.elf'],check=True)
    for fmt,ext in [('ihex','hex'),('binary','bin')]:
        sp.run(['arm-none-eabi-objcopy','-O',fmt,base+'.elf',base+'.'+ext],check=True)
    b=Path(base+'.bin').read_bytes()
    stack,reset=struct.unpack_from('<II',b)
    assert stack==0x20020000 and reset&1 and 0x8000000<reset<0x8000000+len(b)<=0x8080000
    assert b'AUTO RUN' in b
