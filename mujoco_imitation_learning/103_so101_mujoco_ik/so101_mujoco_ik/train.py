from __future__ import annotations

from pathlib import Path


def train_act(
    dataset_root: str | Path,
    repo_id: str,
    output_dir: str | Path,
    steps: int = 100_000,
    batch_size: int = 32,
    device: str | None = None,
    log_freq: int = 100,
) -> None:
    try:
        import torch
        from lerobot.configs.types import FeatureType
        from lerobot.datasets.lerobot_dataset import LeRobotDataset, LeRobotDatasetMetadata
        try:  # [Windows/LeRobot 0.7 호환] 0.5 이후 lerobot.utils.feature_utils로 이동
            from lerobot.utils.feature_utils import dataset_to_policy_features
        except ImportError:
            from lerobot.datasets.utils import dataset_to_policy_features
        from lerobot.policies.act.configuration_act import ACTConfig
        from lerobot.policies.act.modeling_act import ACTPolicy
        from lerobot.policies.factory import make_pre_post_processors
    except ImportError as exc:
        raise RuntimeError("Training requires torch and lerobot; install requirements.txt") from exc

    dataset_root = Path(dataset_root).expanduser().resolve()
    output_dir = Path(output_dir).expanduser().resolve()
    output_dir.mkdir(parents=True, exist_ok=True)
    requested_device = device or ("cuda" if torch.cuda.is_available() else "cpu")
    if requested_device.startswith("cuda") and not torch.cuda.is_available():
        raise RuntimeError(
            "CUDA was requested, but PyTorch cannot access a CUDA device. "
            "Run with '--device cpu' for a smoke test, or restore the NVIDIA "
            "driver/device before CUDA training. Check `nvidia-smi` and "
            "`python -c \"import torch; print(torch.cuda.is_available())\"`."
        )
    device_obj = torch.device(requested_device)
    metadata = LeRobotDatasetMetadata(repo_id, root=dataset_root)
    features = dataset_to_policy_features(metadata.features)
    outputs = {k: v for k, v in features.items() if v.type is FeatureType.ACTION}
    inputs = {k: v for k, v in features.items() if k not in outputs}
    config = ACTConfig(
        input_features=inputs, output_features=outputs, device=str(device_obj)
    )
    policy = ACTPolicy(config).to(device_obj).train()
    preprocessor, postprocessor = make_pre_post_processors(config, dataset_stats=metadata.stats)

    def deltas(indices):
        return [0.0] if indices is None else [i / metadata.fps for i in indices]

    # ACT needs a future action chunk, but this version expects the current
    # camera frame as BCHW. Adding an image delta of [0] would introduce an
    # extra singleton time axis (BTCHW) and break the ResNet backbone.
    delta_timestamps = {"action": deltas(config.action_delta_indices)}
    dataset = LeRobotDataset(repo_id, root=dataset_root, delta_timestamps=delta_timestamps)
    loader = torch.utils.data.DataLoader(
        dataset, batch_size=batch_size, shuffle=True, drop_last=True,
        num_workers=0, pin_memory=device_obj.type == "cuda",
    )
    optimizer = config.get_optimizer_preset().build(policy.parameters())
    # [진행 막대] 터미널에서 직접 실행하면 tqdm 막대(속도·남은 시간 표시),
    # 로그 파일로 보내면(run_pipeline.ps1) 기존처럼 log_freq마다 step 줄을 출력한다.
    import sys
    bar = None
    if sys.stderr.isatty():
        try:
            from tqdm import tqdm
            bar = tqdm(total=steps, desc="ACT 학습", unit="step", dynamic_ncols=True, smoothing=0.05)
        except ImportError:
            pass
    iterator = iter(loader)
    for step in range(1, steps + 1):
        try:
            batch = next(iterator)
        except StopIteration:
            iterator = iter(loader)
            batch = next(iterator)
        batch = preprocessor(batch)
        loss, info = policy.forward(batch)
        loss.backward()
        optimizer.step()
        optimizer.zero_grad(set_to_none=True)
        if bar is not None:
            bar.update(1)
            if step == 1 or step % 10 == 0:
                bar.set_postfix(loss=f"{loss.item():.4f}", refresh=False)
            if step % (log_freq * 10) == 0:  # 막대 위에 가끔 기록을 남김
                bar.write(f"step {step:07d}/{steps:07d} loss={loss.item():.6f}")
        elif step == 1 or step % log_freq == 0:
            print(f"step {step:07d}/{steps:07d} loss={loss.item():.6f}")
    if bar is not None:
        bar.close()
    policy.save_pretrained(output_dir)
    preprocessor.save_pretrained(output_dir)
    postprocessor.save_pretrained(output_dir)
    print(f"checkpoint saved to {output_dir}")
