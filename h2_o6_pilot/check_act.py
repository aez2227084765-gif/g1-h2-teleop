"""Offline ACT shape and gradient check only. No robot or dataset access."""
import torch
from lerobot.configs.types import FeatureType as F, PolicyFeature
from lerobot.policies.act.configuration_act import ACTConfig
from lerobot.policies.act.modeling_act import ACTPolicy

torch.manual_seed(7)
torch.set_num_threads(2)
for sides in (("right",), ("left", "right")):
    dim = 13 * len(sides)  # 7 arm radians + 6 normalized O6 channels per side
    views = ["observation.images.head"] + [f"observation.images.{s}_wrist" for s in sides]
    cfg = ACTConfig(
        device="cpu", pretrained_backbone_weights=None,
        input_features={"observation.state": PolicyFeature(F.STATE, (dim,)),
                        **{v: PolicyFeature(F.VISUAL, (3, 64, 64)) for v in views}},
        output_features={"action": PolicyFeature(F.ACTION, (dim,))},
        chunk_size=30, n_action_steps=5, dim_model=128, dim_feedforward=512,
        n_encoder_layers=2, n_vae_encoder_layers=2,
    )
    policy = ACTPolicy(cfg)
    obs = {"observation.state": torch.rand(2, dim), **{v: torch.rand(2,3,64,64) for v in views}}
    loss, _ = policy({**obs, "action": torch.rand(2,30,dim),
                      "action_is_pad": torch.zeros(2,30,dtype=torch.bool)})
    loss.backward()
    norm = torch.nn.utils.clip_grad_norm_(policy.parameters(), 1., error_if_nonfinite=True)
    assert torch.isfinite(loss) and norm > 0
    policy.eval()
    with torch.no_grad():
        pred = policy.predict_action_chunk(obs)
    assert pred.shape == (2,30,dim) and torch.isfinite(pred).all()
    print(sides, tuple(pred.shape), "OK")
