import json
import omni.usd
s=omni.usd.get_context().get_stage()
rows=[]
for p in s.TraverseAll():
 if 'Transform' in p.GetName() or 'CameraMountPublisher' in p.GetName():
  rows.append({'prim':str(p.GetPath()),'type':p.GetTypeName(),'attributes':[{'name':a.GetName(),'value':str(a.Get()),'connections':[str(x) for x in a.GetConnections()]} for a in p.GetAttributes() if a.GetName().startswith('inputs:')]})
print(json.dumps(rows))
