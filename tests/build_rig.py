"""Optional Linux evaluation backend, compiled against an existing Webots install."""
import argparse
from pathlib import Path
import shutil
import subprocess
import tempfile

def build(home=None):
    home=Path(home) if home else Path(shutil.which('webots')).resolve().parent
    lib=home/'lib/webots'
    output=Path(tempfile.mkdtemp(prefix='m3-ode-'))/'vehicle.so'
    subprocess.run(['cc','-O2','-shared','-fPIC','-I'+str(home/'include/ode'),
                    str(Path(__file__).parent/'rig/vehicle.c'),'-L'+str(lib),
                    '-Wl,-rpath,'+str(lib),'-lode','-lm','-o',str(output)],check=True)
    return output

if __name__=='__main__':
    parser=argparse.ArgumentParser()
    parser.add_argument('--webots-home')
    print(build(parser.parse_args().webots_home))
