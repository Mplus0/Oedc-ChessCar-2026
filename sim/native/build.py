"""Optional local build, same floating-point semantics; if unavailable the Python implementation is used."""
import os,shlex,shutil,subprocess,sys,sysconfig
from pathlib import Path

def main():
    here=Path(__file__).resolve().parent;out=here.parent/('_chess_geometry'+sysconfig.get_config_var('EXT_SUFFIX'))
    compiler=shlex.split(os.environ.get('CC') or shutil.which('cc') or sysconfig.get_config_var('CC') or 'cc')
    cmd=compiler+['-O3','-std=c99','-fPIC','-fno-fast-math','-ffp-contract=off','-shared','-I'+sysconfig.get_paths()['include']]
    if sys.platform=='darwin':cmd+=['-undefined','dynamic_lookup']
    if sys.platform not in ('linux','darwin'):raise SystemExit('Optional compiler helper supports Linux/macOS. Python geometry works without it.')
    # Leave any working build intact if compilation fails.
    tmp=out.with_name(out.name+'.build');subprocess.run(cmd+[str(here/'geometry_fast.c'),'-o',str(tmp),'-lm'],check=True);tmp.replace(out)
    print(out.name)
if __name__=='__main__':main()
