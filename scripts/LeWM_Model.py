"""Shared LeWM Cube builder."""
import json
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
EXTERNAL = ROOT / "external" / "le-wm"
CHECKPOINT = ROOT / "checkpoints" / "hf_cube"
if not (EXTERNAL / "jepa.py").is_file():
    raise FileNotFoundError(EXTERNAL / "jepa.py")
sys.path.insert(0, str(EXTERNAL))
import torch
from torch import nn
import stable_pretraining as spt
from jepa import JEPA
from module import ARPredictor, Embedder, MLP

def build(cfg):
    enc = cfg["encoder"]
    encoder = spt.backbone.utils.vit_hf(
        enc["size"], patch_size=enc["patch_size"], image_size=enc["image_size"],
        pretrained=False, use_mask_token=False)
    def args(name):
        return {k:v for k,v in cfg[name].items() if not k.startswith("_")}
    def mlp(name):
        c = cfg[name]
        return MLP(input_dim=c["input_dim"], output_dim=c["output_dim"],
                   hidden_dim=c["hidden_dim"], norm_fn=nn.BatchNorm1d)
    return JEPA(encoder=encoder, predictor=ARPredictor(**args("predictor")),
                action_encoder=Embedder(**args("action_encoder")),
                projector=mlp("projector"), pred_proj=mlp("pred_proj"))

def load_model(device="cpu"):
    cfg = json.loads((CHECKPOINT / "config.json").read_text())
    if cfg["action_encoder"]["input_dim"] != 25:
        raise ValueError("Expected five grouped 5D actions")
    model = build(cfg)
    weights = torch.load(CHECKPOINT / "weights.pt", map_location="cpu", weights_only=True)
    model.load_state_dict(weights, strict=True)
    return model.to(device).eval(), cfg


