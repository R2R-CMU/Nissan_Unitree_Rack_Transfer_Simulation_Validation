# Static check (no code of the module is run): undefined global names in trimstack modules. Used by test_undefined_names.
"""List global names that a module reads but never defines (no code of the module is run). Usage: undefnames.py FILE..."""
import sys, symtable, builtins, ast
def walk(t,out):
    for s in t.get_symbols():
        if s.is_global() and s.is_referenced() or (t.get_type()=='module' and s.is_referenced() and not s.is_assigned() and not s.is_imported() and not s.is_namespace()): out.setdefault(s.get_name(),[]).append((t.get_name(),t.get_lineno()))
    for c in t.get_children(): walk(c,out)
bad=0
for f in sys.argv[1:]:
    src=open(f).read(); top=symtable.symtable(src,f,'exec'); tree=ast.parse(src)
    defs={s.get_name() for s in top.get_symbols() if s.is_assigned() or s.is_imported() or s.is_namespace()}
    for n in ast.walk(tree):
        if isinstance(n,ast.Global): defs|=set(n.names)
        if isinstance(n,ast.ImportFrom) and any(a.name=='*' for a in n.names): print('STAR import, not decidable:',f,n.lineno)
    out={}; walk(top,out)
    for k,v in sorted(out.items()):
        if k not in defs and not hasattr(builtins,k) and k not in('__file__','__name__','__doc__','__path__','__spec__','__class__'):
            ln=[n.lineno for n in ast.walk(tree) if isinstance(n,ast.Name) and n.id==k]; bad+=1; print('UNDEFINED',f.split('/')[-1],k,'lines',ln[:8])
print('files',len(sys.argv)-1,'undefined',bad)
