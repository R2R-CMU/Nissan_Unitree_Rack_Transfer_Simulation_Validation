"""Scorer-side: did the earlier 'stow_empty_arm' orders (carryon2-ds, option on) bring the arm back to the
single-transfer configuration at hand-close, and did the stance follow? Compared with carryon3-dx (option off)."""
import json,glob,sys,collections
import numpy as np
import armref2_lib as L
for cohort in sys.argv[1:]:
    rows=[]
    for f in sorted(glob.glob(L.R+'stock-%s-*shipment'%cohort)):
        try: rows+=L.order_rows(f)
        except Exception as e: print('skip',f[-60:],repr(e)[:80])
    later=[r for r in rows if r['n']>0]; first=[r for r in rows if r['n']==0]
    if not later: print(cohort,'no rows'); continue
    dv=np.array([r['dev'] for r in later])
    print('%-12s orders-parts %3d | first: dev %.0f deg, stance |%.0f| mm | later: dev median %.0f deg, within 15 deg %d/%d, within 40 deg %d/%d, stance |%.0f| mm (signed %.0f), unaided %d/%d'%(cohort,len(rows),np.median([r['dev'] for r in first]) if first else -1,np.median([abs(r['dside']) for r in first]) if first else -1,np.median(dv),(dv<15).sum(),len(dv),(dv<40).sum(),len(dv),np.median([abs(r['dside']) for r in later]),np.median([r['dside'] for r in later]),sum(r['unaided'] for r in later),len(later)))
    near=[r for r in later if r['dev']<20]; far=[r for r in later if r['dev']>=20]
    for lab,k in (('  later, arm within 20 deg of singles',near),('  later, arm further',far)):
        if k: print(lab,'n=%d stance |%.0f| mm unaided %d drops %d'%(len(k),np.median([abs(r['dside']) for r in k]),sum(r['unaided'] for r in k),sum(r['drop'] for r in k)))
