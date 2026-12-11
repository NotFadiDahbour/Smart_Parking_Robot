"""Check the subset of WBT syntax used in this project against the installed schemas.

This check expands the local PROTO references and texture paths. A native
Webots run is still required to validate field semantics, rendering and physics.
"""
import argparse
from dataclasses import dataclass
import json
import os
from pathlib import Path
import re
import shutil
import sys
import tempfile

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "scenarios"))
from launch import prepare

schemas = {}
protos = {}

@dataclass
class Node:
    kind:str
    fields:dict
class Reader:
    def __init__(self,p,bindings=None):
        self.path=p
        self.ts=re.findall(r'"[^"]*"|[\[\]{}]|[^\s,\[\]{}"]+',re.sub(r'(?m)^\s*#.*$','',p.read_text(encoding='utf-8')))
        self.i=0; self.defs={}; self.bindings=bindings or {}; self.nodes=[]
    def peek(self):return self.ts[self.i] if self.i<len(self.ts) else None
    def take(self,w=None):
        tok=self.peek(); self.i+=1
        assert tok is not None and (not w or w==tok),(self.path,self.i,w,tok)
        return tok
    def val(self,ty):
        if self.peek()=='IS':
            self.take(); return self.bindings[self.take()]
        if ty.startswith('MF'):
            self.take('['); arr=[]
            while self.peek()!=']': arr.append(self.val('SF'+ty[2:]))
            self.take(']');return arr
        if ty=='SFNode': return self.node()
        if ty=='SFString': return json.loads(self.take())
        if ty=='SFBool':
            s=self.take(); assert s in ['TRUE','FALSE'];return s=='TRUE'
        if ty=='SFInt32':return int(self.take())
        if ty=='SFFloat':return float(self.take())
        return tuple(float(self.take()) for i in range({'SFVec2f':2,'SFVec3f':3,'SFRotation':4,'SFColor':3}[ty]))
    def node(self):
        key=None
        if self.peek()=='DEF':
            self.take(); key=self.take()
        if self.peek()=='USE':
            self.take();return self.defs[self.take()]
        kind=self.take(); self.take('{'); fields={}
        while self.peek()!='}':
            field=self.take()
            assert field not in fields,(kind,field)
            fields[field]=self.val(schemas[kind][field])
        self.take('}');res=Node(kind,fields)
        if kind=='ImageTexture':
            for url in fields['url']:
                assert (self.path.parent/url).is_file(),url
                fields['url']=[str((self.path.parent/url).resolve())]
        if kind in protos:
            src,bindings,start=protos[kind]; other=Reader(src,bindings|fields);other.i=start
            res=other.node();other.take('}');assert other.peek() is None
        if key:self.defs[key]=res
        return res
    def file(self):
        while self.peek()=='EXTERNPROTO':
            self.take(); p=self.path.parent/json.loads(self.take()); assert p.is_file()
            if p.stem not in protos: Reader(p).file()
        if self.peek()=='PROTO':
            self.take(); kind=self.take();assert kind==self.path.stem
            self.take('['); bindings={}; schemas[kind]={}
            while self.peek()!=']':
                self.take('field');typ=self.take();name=self.take();schemas[kind][name]=typ;bindings[name]=self.val(typ)
            self.take(']');self.take('{');protos[kind]=self.path,bindings,self.i
        else:
            while self.peek():self.nodes.append(self.node())
        return self.nodes

def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--webots-home', type=Path)
    args = parser.parse_args()
    folder = args.webots_home
    if folder is None and os.environ.get('WEBOTS_HOME'):
        folder = Path(os.environ['WEBOTS_HOME'])
    if folder is None and shutil.which('webots'):
        folder = Path(shutil.which('webots')).resolve().parent
    if folder is None or not (folder / 'resources/nodes').is_dir():
        parser.error('Pass --webots-home with the Webots R2027a installation folder.')
    for schema_file in (folder / 'resources/nodes').glob('*.wrl'):
        fields = re.findall(
            r'^\s*(?:field|w3dField|hiddenField|deprecatedField)\s+(\w+)(?:\{[^}]*\})?\s+(\w+)',
            schema_file.read_text(encoding='utf-8'), re.M)
        schemas[schema_file.stem] = {name: kind for kind, name in fields}
    for letter in 'ABCDE':
        with tempfile.TemporaryDirectory() as stage:
            protos.clear()
            path = prepare(Path(stage), letter, 0, 'center_tread', 'audit', Path(stage)/'logs')
            reader = Reader(path)
            nodes = reader.file()
            robot = reader.defs['SHUTTLE']
            assert robot.kind == 'Robot' and robot.fields['controller'] == 'parking_controller'
            assert reader.defs['MONITOR'].fields['supervisor']
            assert reader.defs['WORKS'].fields['boundingObject'].kind == 'Box'
            assert any(child.kind == 'Display' for child in robot.fields['children'])
            print(f'{letter} passed static expansion. {len(nodes)} top-level nodes, {len(protos)} local PROTOs.')


if __name__ == '__main__':
    main()
