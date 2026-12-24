import re,sys,collections
b=open(sys.argv[1],'rb').read(); c=collections.Counter()
for m in re.finditer(rb'(?:[\x20-\x7e]\x00){6,200}',b):
    s=m.group().decode('utf-16le')
    for q in re.findall(r'[^\\/|<>"]+\.(?:ipt|iam)',s,re.I): c[q.strip()]+=1
for q,n in sorted(c.items()): print(n,q)
for m in re.finditer(rb'(?:[\x20-\x7e]\x00){3,80}',b):
    s=m.group().decode('utf-16le')
    if re.search(r'\bmass\b|weight',s,re.I): print('MASS?',s[:100])
