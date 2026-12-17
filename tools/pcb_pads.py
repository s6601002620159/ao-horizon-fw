import re, sys, json
txt = open(sys.argv[1], encoding='utf-8').read()
# tokenize s-expr minimal
def parse(s):
    tok = re.compile(r'\(|\)|"(?:[^"\\]|\\.)*"|[^\s()]+')
    stack=[[]]
    for m in tok.finditer(s):
        t=m.group(0)
        if t=='(':
            stack.append([])
        elif t==')':
            x=stack.pop(); stack[-1].append(x)
        else:
            stack[-1].append(t[1:-1] if t.startswith('"') else t)
    return stack[0][0]
root=parse(txt)
out={}
for fp in root:
    if isinstance(fp,list) and fp and fp[0]=='footprint':
        ref=None; val=None; pads=[]
        for it in fp:
            if isinstance(it,list) and it and it[0]=='property':
                if it[1]=='Reference': ref=it[2]
                if it[1]=='Value': val=it[2]
            if isinstance(it,list) and it and it[0]=='pad':
                num=it[1]; net=None
                for p in it:
                    if isinstance(p,list) and p and p[0]=='net':
                        net=p[-1]
                pads.append((num,net))
        out[ref]={'value':val,'lib':fp[1],'pads':pads}
json.dump(out,open(sys.argv[2],'w'),ensure_ascii=False,indent=0)
print(len(out),'footprints')
