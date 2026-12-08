import re, sys
seen, out = set(), []
for p in sys.argv[1:]:
    for e in re.split(r'(?m)^(?=@)', open(p).read()):
        m = re.match(r'@\w+\{([^,]+),', e)
        if m and m.group(1) not in seen:
            seen.add(m.group(1)); out.append(e)
print("".join(out))
