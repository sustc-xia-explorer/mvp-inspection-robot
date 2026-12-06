#!/usr/bin/env python3
"""Train DUNE with Python NeuPAN; reserve a new output directory every run."""
import argparse
from datetime import datetime, timezone, timedelta
import hashlib
import json
import os
from pathlib import Path
import random
import re
import sys
import traceback

import yaml

ROOT = Path(__file__).resolve().parent.parent


def reserve_directory(parent, name):
    if not re.fullmatch(r'[A-Za-z0-9_-]+', name):
        raise ValueError('model_name must contain only letters, digits, underscores and hyphens')
    parent.mkdir(parents=True, exist_ok=True)
    for index in range(10000):
        path = parent / (name if index == 0 else name + '_' + str(index))
        try:
            path.mkdir(exist_ok=False)
            return path
        except FileExistsError:
            continue
    raise RuntimeError('Cannot reserve a new model directory')


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--config', type=Path, default=ROOT/'neupan_cpp_ros1/config/fw_mini_dune_train.yaml')
    parser.add_argument('--threads', type=int, default=2)
    parser.add_argument('--seed', type=int, default=42)
    parser.add_argument('--run-info', type=Path)
    parser.add_argument('--export', action='store_true', help='Export a separately named NPTF .bin after training')
    args = parser.parse_args()
    if args.threads < 1:
        parser.error('--threads must be positive')
    config_path = args.config.expanduser().resolve()
    config = yaml.safe_load(config_path.read_text())
    if config['train'].get('direct_train') is not True:
        parser.error('train.direct_train must be true for this noninteractive training entry')
    name = config['train']['model_name']
    output = reserve_directory(ROOT/'tools/model', name)
    (output/'config.yaml').write_text(yaml.safe_dump(config, sort_keys=False))
    state = dict(state='starting', pid=os.getpid(), config=str(config_path),
        config_sha256=hashlib.sha256(config_path.read_bytes()).hexdigest(),
        output=str(output), model_name=name, threads=args.threads, seed=args.seed,
        started=datetime.now(timezone(timedelta(hours=8))).isoformat(),
        vehicle_metadata=config.get('vehicle_metadata', {}))

    def status(**values):
        state.update(values)
        for path in [output/'run.json'] + ([args.run_info] if args.run_info else []):
            path = path.expanduser().resolve()
            path.parent.mkdir(parents=True, exist_ok=True)
            temporary = path.with_suffix(path.suffix+'.tmp')
            temporary.write_text(json.dumps(state, indent=2)+'\n')
            temporary.replace(path)

    status()
    print('Independent model output:', output, flush=True)
    try:
        # Keep the desktop responsive; also constrain BLAS before Python starts.
        os.nice(10)
        import numpy as np
        import torch
        import cvxpy
        from neupan import neupan
        from neupan.blocks import DUNETrain
        torch.set_num_threads(args.threads)
        torch.set_num_interop_threads(1)
        random.seed(args.seed)
        np.random.seed(args.seed)
        torch.manual_seed(args.seed)
        if 'ECOS' not in cvxpy.installed_solvers():
            raise RuntimeError('Python NeuPAN training requires the ECOS solver')
        planner = neupan.init_from_yaml(str(config_path))
        dune = planner.pan.dune_layer
        # Same upstream trainer as planner.train_dune(), using our atomically
        # reserved directory so adding snapshots cannot trigger another suffix.
        trainer = DUNETrain(dune.model, dune.G, dune.h, str(output))
        status(state='running', stage='dataset_generation_then_training',
            torch_version=torch.__version__, device=str(dune.G.device),
            robot_G=dune.G.detach().cpu().tolist(), robot_h=dune.h.detach().cpu().tolist())
        checkpoint = trainer.start(**config['train'])
        status(stage='training_finished', checkpoint=str(checkpoint))
        if args.export:
            sys.path.insert(0, str(ROOT/'libneupan/tools'))
            from export_dune_weights import export
            model = output/(output.name+'.bin')
            if model.exists():
                raise FileExistsError('Refusing to overwrite '+str(model))
            body = config['robot']
            export(str(checkpoint), str(model), body['length'], body['width'], body.get('wheelbase', 0.), 4)
            status(exported_model=str(model), exported_model_sha256=hashlib.sha256(model.read_bytes()).hexdigest())
        status(state='complete', stage='complete')
        return 0
    except KeyboardInterrupt:
        status(state='interrupted')
        raise
    except Exception as exc:
        status(state='failed', error=str(exc))
        traceback.print_exc()
        return 1

if __name__ == '__main__':
    raise SystemExit(main())
