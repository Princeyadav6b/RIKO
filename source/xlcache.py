"""openpyxl saves formulas without results, so viewers that do not calculate show blanks. This works out each result and stores it next to its formula."""
import openpyxl, re, math, zipfile, shutil, sys
def run(f):
    b=openpyxl.load_workbook(f); V={}
    rng=lambda s,r:[c.value if (s,c.coordinate) not in V else V[s,c.coordinate] for row in b[s][r.replace('$','')] for c in row]
    def ref(s,a): a=a.replace('$',''); return V.get((s,a),b[s][a].value)
    def ev(s,t):
        m=re.fullmatch(r"=ROUNDUP\(\((\w+)\+(\w+)\+(\S+?)\)\*\(1\+(\S+?)\),-1\)",t)
        if m: a=[ref(s,x) for x in m.groups()]; return math.ceil(round((a[0]+a[1]+a[2])*(1+a[3])/10,9))*10
        m=re.fullmatch(r"=COUNTIF\((\w+)!([^,]+),(\w+)\)",t)
        if m: return rng(m[1],m[2]).count(ref(s,m[3]))
        m=re.fullmatch(r"=SUMIF\((\w+)!([^,]+),(\w+),\w+!([^)]+)\)/1000",t)
        if m: k=ref(s,m[3]); return sum(v for c,v in zip(rng(m[1],m[2]),rng(m[1],m[4])) if c==k)/1000
        m=re.fullmatch(r"=ROUNDUP\((\w+)\*([\d.]+),0\)",t)
        if m: return math.ceil(round(ref(s,m[1])*float(m[2]),9))
        m=re.fullmatch(r"=SUM\((\S+)\)",t)
        if m: return sum(x for x in rng(s,m[1]) if isinstance(x,(int,float)))
        m=re.fullmatch(r"=(\w+)\*(\w+)",t)
        if m: return ref(s,m[1])*ref(s,m[2])
        m=re.fullmatch(r'=IF\((\w+)="","",(\w+)\*(\w+)/1000\)',t)
        if m: return '' if ref(s,m[1]) in(None,'') else ref(s,m[2])*ref(s,m[3])/1000
        m=re.fullmatch(r'=IF\((\w+)="","",(\w+)\*(\w+)\)',t)
        if m: return '' if ref(s,m[1]) in(None,'') else ref(s,m[2])*ref(s,m[3])
        raise ValueError(s+' '+t)
    for w in b:
        for row in w:
            for c in row:
                if isinstance(c.value,str) and c.value.startswith('='): V[w.title,c.coordinate]=ev(w.title,c.value)
    z=zipfile.ZipFile(f); o=zipfile.ZipFile(f+'.t','w',zipfile.ZIP_DEFLATED); n=0
    for it in z.namelist():
        d=z.read(it)
        m=re.fullmatch(r'xl/worksheets/sheet(\d+)\.xml',it)
        if m:
            t=b.worksheets[int(m[1])-1].title; x=d.decode()
            def fix(q):
                nonlocal n
                v=V[t,q[2]]; n+=1; a=q[1]+q[3]; a=re.sub(r' t="\w+"','',a)
                return f'<c{a}{" t=%sstr%s"%(chr(34),chr(34)) if v=="" else ""}>{q[4]}<v>{v if v=="" else repr(v)}</v></c>'
            x=re.sub(r'<c((?: [a-z]+="[^"]*")*? r="([A-Z]+\d+)")((?: [a-z]+="[^"]*")*)>(<f>.*?</f>)<v ?/?>(?:</v>)?</c>',fix,x); d=x.encode()
        o.writestr(it,d)
    o.close(); z.close(); shutil.move(f+'.t',f); assert n==len(V),(n,len(V)); return n
if __name__=='__main__':
    f=sys.argv[1]; print('formula results stored:',run(f)); b=openpyxl.load_workbook(f,data_only=True)
    for s in b: 
        for r in list(s.iter_rows(values_only=True))[-2:]: print(s.title,r)
