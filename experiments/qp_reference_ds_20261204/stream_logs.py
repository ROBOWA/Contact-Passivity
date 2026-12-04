"""Lossless, bounded-memory raw logs in concatenated gzip JSONL members."""
from pathlib import Path
from collections import deque
import json,gzip
class StreamList:
    def __init__(self,path,safe):self.path=Path(path);self.safe=safe;self.buffer=[];self.recent=deque(maxlen=16);self.count=0
    def append(self,value):
        if len(self.buffer)>=50:self.flush()
        self.buffer.append(value);self.recent.append(value);self.count+=1
    def flush(self):
        if self.buffer:
            raw=''.join(json.dumps(self.safe(v),separators=(',',':'),allow_nan=False)+'\n' for v in self.buffer).encode()
            with self.path.open('ab') as f:f.write(gzip.compress(raw,compresslevel=3,mtime=0))
            self.buffer.clear()
    def __len__(self):return self.count
    def __iter__(self):
        self.flush()
        if self.path.exists():
            with gzip.open(self.path,'rt') as f:
                for line in f:yield json.loads(line)
    def __getitem__(self,index):
        if isinstance(index,int) and -len(self.recent)<=index<0:return self.recent[index]
        return list(self)[index]
