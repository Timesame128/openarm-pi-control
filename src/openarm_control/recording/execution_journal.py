"""离线执行证据日志：只追加、来源父链及摘要校验，不具备发送权限。"""
import hashlib
import json
from pathlib import Path


def canonical(value):
    return json.dumps(value,ensure_ascii=False,sort_keys=True,separators=(',',':'),allow_nan=False)


def digest(value):return hashlib.sha256(canonical(value).encode('utf-8')).hexdigest()


class ExecutionJournal:
    """同步文件写入仅用于离线编译；真机运行层尚未使用这个写入器。

    哈希链帮助检测与已保存摘要不一致的修改，不是数字签名或真实性认证。
    先写完整行再提交内存状态，写入失败不能计为成功记录。
    """
    def __init__(self,path):
        self.file=Path(path).open('x',encoding='utf-8');self.previous='0'*64
        self.count=0;self.ids=set();self.fault=False

    def append(self,kind,event_time_ns,data,parents=()):
        if self.fault:raise RuntimeError('Journal write fault is latched')
        if type(event_time_ns) is not int or event_time_ns<0:raise ValueError('Invalid event time')
        parents=list(dict.fromkeys(parents))
        if any(parent not in self.ids for parent in parents):raise ValueError('Missing journal parent')
        body=dict(kind=kind,event_time_ns=event_time_ns,data=data,parents=parents)
        identity='e_'+digest(body)
        if identity in self.ids:raise ValueError('Duplicate journal event')
        entry=dict(schema='pi05_execution_event_v1',ordinal=self.count,event_id=identity,
                   previous_hash=self.previous,**body)
        entry['record_hash']=digest(entry)
        try:self.file.write(canonical(entry)+'\n');self.file.flush()
        except Exception:
            self.fault=True;raise
        self.previous=entry['record_hash'];self.count+=1;self.ids.add(identity)
        return identity

    def close(self):self.file.close()


def verify_journal(path,*,expected_file_sha256=None):
    path=Path(path)
    if expected_file_sha256 is not None:
        if hashlib.sha256(path.read_bytes()).hexdigest()!=expected_file_sha256:
            raise ValueError('Journal file digest mismatch')
    previous='0'*64;ids=set();count=0
    with path.open(encoding='utf-8') as f:
        for line in f:
            if not line.endswith('\n'):raise ValueError('Interrupted journal tail')
            row=json.loads(line);claimed=row.pop('record_hash')
            if (row['schema']!='pi05_execution_event_v1' or row['ordinal']!=count
                    or row['previous_hash']!=previous or digest(row)!=claimed):
                raise ValueError('Journal hash chain or ordinal mismatch')
            body={k:row[k] for k in ('kind','event_time_ns','data','parents')}
            if row['event_id']!='e_'+digest(body) or row['event_id'] in ids:
                raise ValueError('Journal event identity mismatch')
            if any(p not in ids for p in row['parents']):raise ValueError('Broken journal source link')
            ids.add(row['event_id']);previous=claimed;count+=1
    return dict(passed=True,records=count,chain_head=previous)
