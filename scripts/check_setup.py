"""Check that everything this project needs is in place on this Mac. Changes nothing.

    python -m scripts.check_setup
"""
import importlib.metadata
import os
import shutil
import sys

results = []


def check(name, ok, detail=''):
    results.append(ok)
    print(f"  {'OK  ' if ok else 'FAIL'}  {name}{('  - ' + detail) if detail else ''}")


def info(name, detail):
    print(f'  --    {name}  - {detail}')


print('Python environment')
check('Python 3.11', sys.version_info[:2] == (3, 11), sys.executable)
check('conda env "crazyformation"', os.sep + 'crazyformation' + os.sep in sys.executable,
      '' if 'crazyformation' in sys.executable else 'run: conda activate crazyformation')
for pkg in ('cflib', 'numpy', 'scipy', 'matplotlib', 'pyusb'):
    try:
        check(pkg, True, importlib.metadata.version(pkg))
    except importlib.metadata.PackageNotFoundError:
        check(pkg, False, 'not installed - run: pip install -r requirements.txt')

# /usr/bin/git on this Mac is only a stub that asks to install Xcode tools, so use the env's git.
git = os.path.join(sys.prefix, 'bin', 'git')
check('git in the conda env', os.path.exists(git),
      git if os.path.exists(git) else 'run: conda install -n crazyformation -c conda-forge git')
if os.path.exists(git) and shutil.which('git') != git:
    info('git on PATH', f'{shutil.which("git")} (run: conda activate crazyformation)')

print('\nUSB access (libusb)')
try:
    import usb.backend.libusb1 as b
    check('libusb backend', b.get_backend() is not None)
except Exception as e:
    check('libusb backend', False, str(e))

print('\nHardware right now (information only)')
try:
    from cflib.drivers.crazyradio import get_serials
    n = len(get_serials())
    info('Crazyradio', f'{n} plugged in' if n else 'not plugged in')
except Exception as e:
    info('Crazyradio', f'could not check ({e})')

print('\n' + ('Everything is set up.' if all(results) else 'Something is missing, see FAIL lines above.'))
sys.exit(0 if all(results) else 1)
