from OCP.STEPCAFControl import STEPCAFControl_Reader
from OCP.TDocStd import TDocStd_Document
from OCP.TCollection import TCollection_ExtendedString
from OCP.XCAFApp import XCAFApp_Application
from OCP.XCAFDoc import XCAFDoc_DocumentTool
from OCP.TDF import TDF_Label
from OCP.collections import Sequence_TDF_Label as Seq
from OCP.TDataStd import TDataStd_Name
from OCP.TopLoc import TopLoc_Location

def load(path):
    app = XCAFApp_Application.GetApplication_s()
    doc = TDocStd_Document(TCollection_ExtendedString("XmlOcaf"))
    app.NewDocument(TCollection_ExtendedString("MDTV-XCAF"), doc)
    r = STEPCAFControl_Reader(); r.SetNameMode(True)
    r.ReadFile(path); r.Transfer(doc)
    st = XCAFDoc_DocumentTool.ShapeTool_s(doc.Main())
    def name(l):
        n = TDataStd_Name()
        return n.Get().ToExtString() if l.FindAttribute(TDataStd_Name.GetID_s(), n) else "?"
    out = []   # (path tuple of names, part name, world shape)
    def walk(label, loc, path):
        if st.IsReference_s(label):
            ref = TDF_Label(); st.GetReferredShape_s(label, ref)
            walk(ref, loc.Multiplied(st.GetLocation_s(label)), path); return
        if st.IsAssembly_s(label):
            comps = Seq(); st.GetComponents_s(label, comps)
            for i in range(1, comps.Length()+1):
                walk(comps.Value(i), loc, path + (name(label),))
        else:
            out.append((path, name(label), st.GetShape_s(label).Located(loc)))
    roots = Seq(); st.GetFreeShapes(roots)
    for i in range(1, roots.Length()+1):
        walk(roots.Value(i), TopLoc_Location(), ())
    return out
