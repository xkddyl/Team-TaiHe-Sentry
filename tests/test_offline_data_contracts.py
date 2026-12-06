import numpy as np
import pytest
from tools.offline_data_contracts import validate_se3, finite_measurement, verify_delivery_binding

def test_rigid_transform():
    matrix=np.eye(4);matrix[:3,3]=[1,2,3]
    assert np.array_equal(validate_se3(matrix),matrix)

@pytest.mark.parametrize("kind",["scale","singular","reflection","last_row","nan"])
def test_invalid_rigid_transform(kind):
    matrix=np.eye(4)
    if kind=="scale":matrix[0,0]=2
    if kind=="singular":matrix[0,0]=0
    if kind=="reflection":matrix[0,0]=-1
    if kind=="last_row":matrix[3,0]=.1
    if kind=="nan":matrix[0,3]=np.nan
    with pytest.raises(ValueError):validate_se3(matrix)

@pytest.mark.parametrize("value",[None,np.nan,np.inf,"bad",True])
def test_missing_is_not_zero(value):
    assert finite_measurement(value)=={"valid":False,"value":None}

def test_zero_is_valid():
    assert finite_measurement(0)=={"valid":True,"value":0.}

def test_binding_rejects_old_versions():
    sha="a"*40;digest="b"*64
    evidence=dict(source_sha=sha,asset_manifest_sha256=digest,status="PASS")
    review=dict(source_sha=sha,asset_manifest_sha256=digest,approved=True)
    assert verify_delivery_binding(sha,digest,evidence,review)["version_binding"]=="PASS"
    for record in [evidence,review]:
        old=record["source_sha"];record["source_sha"]="c"*40
        with pytest.raises(ValueError):verify_delivery_binding(sha,digest,evidence,review)
        record["source_sha"]=old
    review["asset_manifest_sha256"]="d"*64
    with pytest.raises(ValueError):verify_delivery_binding(sha,digest,evidence,review)
