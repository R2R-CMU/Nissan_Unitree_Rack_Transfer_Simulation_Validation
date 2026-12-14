"""One simulation subprocess. Keep the station responsive while physics runs."""
import sys
from .job import STORE,read
from .engine import run

if __name__=='__main__':
    f=STORE/sys.argv[1]
    run(f,read(f/'config.json'),live=True)

