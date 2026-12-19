def parse_entries(data: bytes):
    for raw in data.split(b'\0'):
        if not raw:
            continue
        kind, rest = chr(raw[0]), raw[1:].decode(errors='replace')
        if kind == 'F':
            name, size = rest.split('\t')[:2]
            yield kind, name, int(size)
        else:                      # 'D' 或 'S'
            yield kind, rest, None
