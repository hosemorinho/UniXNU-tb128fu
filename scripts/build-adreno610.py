#!/usr/bin/env python3
"""Adreno610 (drivers/Adreno610, NativeAdreno for the TB128FU's Adreno 610: a6xx without a GMU): build/adreno610/libAdreno610.a,
the archive that CONFIG_XNU_NATIVE_ADRENO links (CONFIG_XNU_NATIVE_ADRENO_ARCHIVE). UniXNU-sheng builds Adreno740's archive from
NativeAdrenoService.cpp plus the GMU and HFI kits (build-arm-driver.py Adreno740, build-adreno740-kits.py); this board has no GMU,
so the archive holds only the GPU context, ring, submission, timer, user client and publication objects with the SMMU and PM4
kits, and the board probe (package/GpuProbe.cpp, tb128fu-gpu=7) drives them. build-adreno740-accelerator.py --component
Adreno610 runs next and adds the staged accelerator class to this archive. No firmware is embedded here: the SQE and zap images
are the board probe's (build-gop-legacy-display.py)."""
import json, re, subprocess, sys
from pathlib import Path
ROOT = Path(__file__).resolve().parents[1]
c_recipe = json.loads((ROOT / 'build/xnu/ios-obj/DEVELOPMENT_ARM64_BCM2837/bsd/DEVELOPMENT/bsd_init.o.json').read_text().strip().rstrip(','))
cxx_recipe = json.loads((ROOT / 'build/xnu/ios-obj/DEVELOPMENT_ARM64_BCM2837/iokit/DEVELOPMENT/IOPlatformExpert.cpo.json').read_text().strip().rstrip(','))
out = ROOT / 'build/adreno610'
out.mkdir(parents=True, exist_ok=True)
driver = ROOT / 'drivers/Adreno610'
sources = sorted((ROOT / 'kits/ArmSmmu4K').glob('ArmSmmu4K*.c')) + [ROOT / 'kits/AdrenoPM4/AdrenoPM4.c']
# The GPU half of NativeAdreno. Left out: the GMU and its platform nodes, the HFI firmware path, the service that starts
# them (NativeAdrenoService.cpp) and its board glue, and the accelerator (built staged by build-adreno740-accelerator.py).
# Stage a patched NativeAdrenoPublish.cpp expanding simultaneous Metal client slots from 4 to 9
# (1 x 640 MiB for backboardd + 8 x 168 MiB for SpringBoard/Widgets/PosterBoard/iconservicesagent/apps)
# inside the existing 2 GiB SMMU aperture (0x04000000..0x80000000) without modifying the Adreno610 submodule.
publish_src = (driver / 'NativeAdrenoPublish.cpp').read_text()
publish_replacements = [
    ('struct NativeAdrenoClientRecord native_adreno_client_log[8];',
     'struct NativeAdrenoClientRecord native_adreno_client_log[16];'),
    ('struct NativeAdrenoClientText native_adreno_client_text[4];',
     'struct NativeAdrenoClientText native_adreno_client_text[8];'),
    ('enum : unsigned {NativeAdrenoMaxClients=4};\n'
     'static const struct {uint64_t start,bytes;} kClientWindows[NativeAdrenoMaxClients]={\n'
     '    {0x20000000ull,0x40000000ull},{0x60000000ull,0x0AAA9000ull},{0x6AAA9000ull,0x0AAA9000ull},{0x75552000ull,0x0AAA9000ull}};',
     'enum : unsigned {NativeAdrenoMaxClients=9};\n'
     'static const struct {uint64_t start,bytes;} kClientWindows[NativeAdrenoMaxClients]={\n'
     '    {0x04000000ull,0x28000000ull},\n'
     '    {0x2C000000ull,0x0A800000ull},{0x36800000ull,0x0A800000ull},{0x41000000ull,0x0A800000ull},{0x4B800000ull,0x0A800000ull},\n'
     '    {0x56000000ull,0x0A800000ull},{0x60800000ull,0x0A800000ull},{0x6B000000ull,0x0A800000ull},{0x75800000ull,0x0A800000ull}};'),
    ('    bool live_=false;\n'
     '    bool handoffOnly_=false;',
     '    bool live_=false;\n'
     '    bool closing_=false;\n'
     '    bool handoffOnly_=false;'),
    ('IOReturn AGXDeviceUserClient::clientClose()\n'
     '{\n'
     '    dropViews(0);\n'
     '    IOLockLock(g.lock);',
     'IOReturn AGXDeviceUserClient::clientClose()\n'
     '{\n'
     '    IOLockLock(g.lock);\n'
     '    closing_=true;\n'
     '    IOLockUnlock(g.lock);\n'
     '    for(unsigned w=0;w<100 && __atomic_load_n(&native_adreno_view_diag[5],__ATOMIC_ACQUIRE);++w)IOSleep(1);\n'
     '    dropViews(0);\n'
     '    IOSleep(2);\n'
     '    dropViews(0);\n'
     '    IOLockLock(g.lock);'),
    ('    NativeAdrenoMemory *backing=live_?core_->memoryForToken(type):nullptr;',
     '    NativeAdrenoMemory *backing=(live_ && !closing_)?core_->memoryForToken(type):nullptr;'),
    ('        while(removeMappingForDescriptor(view))native_adreno_metal_diag.forced_unmaps=native_adreno_metal_diag.forced_unmaps+1;',
     '        while(IOMemoryMap *map=removeMappingForDescriptor(view)) {map->unmap();map->release();native_adreno_metal_diag.forced_unmaps=native_adreno_metal_diag.forced_unmaps+1;}'),
]
for old, new in publish_replacements:
    if old not in publish_src:
        sys.exit('build-adreno610.py: expected snippet missing from NativeAdrenoPublish.cpp: ' + old.splitlines()[0])
    publish_src = publish_src.replace(old, new, 1)
staged_publish = out / 'NativeAdrenoPublish.cpp'
staged_publish.write_text(publish_src)

# Disconnect any lingering user PTEs before returning non-pooled BO pages to VM so a ledger/Jetsam-killed
# client cannot panic pmap_assert_free.
mem_src = (driver / 'NativeAdrenoMemory.cpp').read_text()
mem_replacements = [
    ('extern "C" {volatile uint32_t native_adreno_trace_stage;}',
     'extern "C" {volatile uint32_t native_adreno_trace_stage; unsigned int pmap_disconnect(unsigned int pn);}'),
    ('        native_adreno_trace_stage=33;\n'
     '        descriptor_->release();descriptor_=nullptr;',
     '        if(spans_)for(size_t i=0;i<span_count_;++i)\n'
     '            for(size_t off=0;off<spans_[i].bytes;off+=4096)\n'
     '                pmap_disconnect(static_cast<unsigned int>((spans_[i].physical+off)>>12));\n'
     '        native_adreno_trace_stage=33;\n'
     '        descriptor_->release();descriptor_=nullptr;'),
]
for old, new in mem_replacements:
    if old not in mem_src:
        sys.exit('build-adreno610.py: expected snippet missing from NativeAdrenoMemory.cpp: ' + old.splitlines()[0])
    mem_src = mem_src.replace(old, new, 1)
staged_mem = out / 'NativeAdrenoMemory.cpp'
staged_mem.write_text(mem_src)

# Raise SMMU VM span capacity (131072 -> 262144) and budget (262144 -> 524288) so multi-client
# scattered BOs + IOSurface imports never hit kIOReturnNoResources in NativeAdrenoVm::preflight,
# and allocate the 5 WC kernel GPU buffers (SQE/ring/memptrs/pwrup/scratch — NOT tables_) from the
# write-combined pool so publishMapped() stops flushing 120 KiB (~49 us) on every GPU submission.
gpuctx_src = (driver / 'NativeAdrenoGpuContext.cpp').read_text()
gpuctx_replacements = [
    ('    for(unsigned i=0;!status && i<GpuBufferCount;++i)\n'
     '        status=buffers_[i].allocate(kBytes[i],report->output_bits,true,kBytes[i]);',
     '    for(unsigned i=0;!status && i<GpuBufferCount;++i) {\n'
     '        status=buffers_[i].allocate(kBytes[i],report->output_bits,true,kBytes[i],native_adreno_wc_enabled!=0);\n'
     '        if(!status && native_adreno_wc_enabled)status=buffers_[i].makeWriteCombined();\n'
     '    }'),
    ('status=vm_.attach(io,smmu_.configHandle(),smmu_.streamsHandle(),&lower,nullptr,131072,262144);',
     'status=vm_.attach(io,smmu_.configHandle(),smmu_.streamsHandle(),&lower,nullptr,262144,524288);'),
]
for old, new in gpuctx_replacements:
    if old not in gpuctx_src:
        sys.exit('build-adreno610.py: expected snippet missing from NativeAdrenoGpuContext.cpp: ' + old.splitlines()[0])
    gpuctx_src = gpuctx_src.replace(old, new, 1)
staged_gpuctx = out / 'NativeAdrenoGpuContext.cpp'
staged_gpuctx.write_text(gpuctx_src)

vm_src = (driver / 'NativeAdrenoVm.cpp').read_text()
vm_replacements = [
    ('if(!io || !context || !streams || (!lower && !upper) || !capacity || capacity>262144 ||',
     'if(!io || !context || !streams || (!lower && !upper) || !capacity || capacity>524288 ||'),
    ('volatile uint32_t native_adreno_written_imports_owned;}',
     'volatile uint32_t native_adreno_written_imports_owned;volatile uint32_t native_adreno_readonly_imports_owned;}'),
    ('        (native_adreno_io_coherent || (native_adreno_written_imports_owned && (permissions&ArmSmmu4KWrite)));',
     '        (native_adreno_io_coherent || (native_adreno_written_imports_owned && (permissions&ArmSmmu4KWrite)) || (native_adreno_readonly_imports_owned && !(permissions&ArmSmmu4KWrite)));'),
]
for old, new in vm_replacements:
    if old not in vm_src:
        sys.exit('build-adreno610.py: expected snippet missing from NativeAdrenoVm.cpp: ' + old)
    vm_src = vm_src.replace(old, new, 1)
staged_vm = out / 'NativeAdrenoVm.cpp'
staged_vm.write_text(vm_src)

staged_map = {
    'NativeAdrenoPublish': staged_publish,
    'NativeAdrenoMemory': staged_mem,
    'NativeAdrenoGpuContext': staged_gpuctx,
    'NativeAdrenoVm': staged_vm,
}
sources += [staged_map.get(name, driver / (name + '.cpp')) for name in (
    'NativeAdrenoGpuContext', 'NativeAdrenoSmmuContext', 'NativeAdrenoSmmuMemory',
    'NativeAdrenoMemory', 'NativeAdrenoCpu', 'NativeAdrenoVm', 'NativeAdrenoRing', 'NativeAdrenoSubmit', 'NativeAdrenoTimer',
    'NativeAdrenoUserClient', 'NativeAdrenoPublish', 'NativeAdrenoCpInit', 'NativeAdrenoIrq')]
objects = []
for source in sources:
    recipe = c_recipe if source.suffix == '.c' else cxx_recipe
    obj = out / (source.stem + ('.kit.o' if source.suffix == '.c' else '.o'))
    command, i = [], 0
    while i < len(recipe['arguments']):
        value = recipe['arguments'][i]
        if value == recipe['file']:
            command.append(str(source))
        elif value == '-o':
            command += ['-o', str(obj)]
            i += 1
        elif value in ('-MF', '-MJ'):
            i += 1
        elif value == '-Xclang' and recipe['arguments'][i + 1].startswith('-W'):
            i += 1
        elif not value.startswith('-W') and value not in ('-MD', '-MP'):
            command.append(value)
        i += 1
    command += ['-I', str(ROOT / 'kits/AdrenoPM4'), '-I', str(ROOT / 'kits/ArmSmmu4K'), '-I', str(ROOT / '.cache/xnu-work/osfmk'),
                '-I', str(driver), '-Wall', '-Wextra', '-Werror',
                '-Wno-unused-parameter', '-Wno-incompatible-sysroot', '-Wno-c99-designator',
                '-Wno-reorder-init-list', '-Wno-deprecated-enum-enum-conversion',
                '-Wno-unknown-warning-option', '-Wno-unnecessary-virtual-specifier']
    result = subprocess.run(command, cwd=recipe['directory'], capture_output=True, text=True)
    if result.returncode:
        sys.exit(str(source) + ':\n' + result.stderr[-2500:])
    objects.append(obj)
archive = out / 'libAdreno610.a'
archive.unlink(missing_ok=True)
subprocess.run(['xcrun', 'ar', 'rcs', archive, *objects], check=True)
# Every NativeAdreno or kit symbol the objects use must be defined by them; the rest is the kernel's.
nm = subprocess.run(['xcrun', 'nm', '-gP', archive], capture_output=True, text=True, check=True).stdout.splitlines()
defined = {f.split()[0] for f in nm if len(f.split()) > 1 and f.split()[1] in 'TSDBC'}
undefined = {f.split()[0] for f in nm if len(f.split()) > 1 and f.split()[1] == 'U'}
missing = sorted(s for s in undefined - defined if re.search(r'NativeAdreno|native_adreno|ArmSmmu4K|AdrenoPM4|Sheng', s))
if missing:
    sys.exit('NativeAdreno symbols used but not built here: ' + ', '.join(missing))
required = ('_NativeAdrenoGpuContextBringup', '_NativeAdrenoGpuContextBuffers', '_NativeAdrenoGpuContextVm', '_native_adreno_publish',
            '_ArmSmmu4KAttachStreams', '_AdrenoPM4Type7')
absent = [s for s in required if s not in defined]
if absent:
    sys.exit('Required definitions absent: ' + ', '.join(absent))
print('PASS: %d NativeAdreno a6xx objects archived' % len(objects))
