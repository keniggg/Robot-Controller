"""Train frozen SIM-E03-A contact prototypes and replay complete held-out sources."""
import argparse
import hashlib
import json
import math
from pathlib import Path
import time

import numpy as np
import torch
from torch import nn

FEATURES = ("left", "right", "valid_left", "valid_right", "missing", "expired", "age_s")
STATES = ("no_contact", "left_only_contact", "right_only_contact", "bilateral_contact")
LEARNED = ("M0_prototype", "M1_prototype", "robot_diagnostic")
ALL = ("R0_instant", "R0_quality", *LEARNED)
DERIVED = Path("datasets/derived")
CONFIG = Path("configs/training_protocol.json")
SPLIT = Path("configs/split_manifest.json")
FROZEN = Path("audit/design_freeze.json")
SOURCE_HEAD = "SIM-E03-A_"


def require(ok, why):
    if not ok:
        raise ValueError(why)


def sha(path):
    h = hashlib.sha256()
    with path.open("rb") as src:
        for part in iter(lambda: src.read(1024 * 1024), b""):
            h.update(part)
    return h.hexdigest()


def read(path):
    return json.loads(path.read_text(encoding="utf-8"))


def write(path, payload):
    path.parent.mkdir(parents=True, exist_ok=True)
    with path.open("x", encoding="utf-8") as stream:
        json.dump(payload, stream, ensure_ascii=False, allow_nan=False, indent=2)
        stream.write("\n")


def line(stream, row):
    stream.write(json.dumps(row, ensure_ascii=False, allow_nan=False, separators=(",", ":")) + "\n")


def array(path, key):
    with np.load(path, allow_pickle=False) as values:
        require(values.files == [key], f"Unapproved fields in {path}: {values.files}")
        return values[key]


def valid_rows(x, age_limit):
    return ((x[:, 2:4] == 1).all(axis=1) & (x[:, 4:6] == 0).all(axis=1)
            & (x[:, 6] <= age_limit + 1e-7))


class Inputs:
    """Feature entry points name only the whitelist partitions; labels remain separate."""

    def __init__(self, root):
        self.root = root / DERIVED

    def tactile(self, trial, condition):
        path = self.root / "observations" / condition / (trial + ".npz")
        x = array(path, "X")
        require(x.dtype == np.float32 and x.ndim == 2 and x.shape[1] == len(FEATURES) and len(x) > 0,
                f"Invalid tactile feature matrix: {path}")
        require(bool(np.isfinite(x).all() and ((x[:, :2] >= 0) & (x[:, :2] < 1)).all()),
                "Invalid relative response")
        require(bool(np.isin(x[:, 2:6], [0, 1]).all() and (x[:, 6] >= 0).all()),
                "Invalid masks or age")
        require(bool((x[:, 2] == x[:, 3]).all() and
                     (x[:, :2][x[:, 2:4] == 0] == 0).all()), "Mask fabrication or nonzero unavailable payload")
        return x

    def robot(self, trial):
        path = self.root / "robot" / (trial + ".npz")
        x = array(path, "X")
        require(x.dtype == np.float32 and x.ndim == 2 and x.shape[1] == 3 and len(x) > 0 and np.isfinite(x).all(),
                f"Invalid robot diagnostic features: {path}")
        return x

    def labels(self, trial):
        path = self.root / "labels" / (trial + ".npz")
        y = array(path, "y")
        require(y.dtype == np.int64 and y.ndim == 1 and len(y) > 0 and np.isin(y, range(4)).all(),
                f"Invalid independent label stream: {path}")
        return y

    def clocks(self, trial, condition):
        path = self.root / "audit" / condition / (trial + ".npz")
        with np.load(path, allow_pickle=False) as values:
            t = values["decision_time_s"]
            source = values["source_time_s"]
            delivery = values["delivery_time_s"]
        known = np.isfinite(source) & (source >= -1e-12)
        require(t.ndim == 1 and len(t) == len(source) == len(delivery) and np.isfinite(t).all() and
                bool((np.diff(t) > 0).all()), "Invalid audit decision time")
        require(bool((source[known] <= delivery[known]+1e-9).all()
                     and (delivery[known] <= t[known]+1e-9).all()), "Detected future observation at replay receipt")
        return t, source, delivery


def checked_fold(fold, trial_groups):
    roles = ("train", "validation", "test")
    assigned = [fold[k] for k in roles]
    require(all(group and len(group) == len(set(group)) for group in assigned), "Empty or duplicate trial list")
    groups = [set(trial_groups[t] for t in ids) for ids in assigned]
    require(not any(a & b for i, a in enumerate(groups) for b in groups[i+1:]), "Physical source split leakage")
    return {role: sorted(g) for role, g in zip(roles, groups)}


def support(y):
    return np.bincount(y, minlength=4).tolist()


def macro_f1(y, pred):
    val = []
    for j in range(4):
        target = y == j
        if target.any():
            guessed = pred == j
            true_pos = int(np.sum(target & guessed))
            val.append((2.0 * true_pos) / (int(target.sum()) + int(guessed.sum())))
    return float(np.mean(val)) if val else None


def stats_features(x, horizon):
    raw = x.astype(np.float64)
    signals, mask = raw[:, :2], raw[:, 2:4]
    end = np.arange(1, len(x)+1)
    begin = np.maximum(0, end-horizon)

    def rolling(v):
        cumulative = np.vstack([np.zeros((1, v.shape[1])), np.cumsum(v, axis=0)])
        return cumulative[end] - cumulative[begin]

    count = rolling(mask)
    divisor = np.maximum(count, 1)
    avg = rolling(signals*mask) / divisor
    std = np.sqrt(np.maximum(rolling(signals**2*mask)/divisor-avg**2, 0))
    ratio = count / (end-begin)[:, None]
    idx = np.arange(len(x))
    delta = np.zeros_like(signals)
    for side in (0,1):
        ix = np.maximum.accumulate(np.where(mask[:, side] == 1, idx, -1))
        prev = np.r_[-1, ix[:-1]]
        usable = (prev >= begin) & (mask[:, side] == 1)
        delta[usable, side] = signals[usable, side] - signals[prev[usable], side]
    return np.column_stack([raw, avg, std, delta, ratio]).astype(np.float32)


def normalizer(training):
    a = np.concatenate(training, axis=0).astype(np.float64)
    mean = a.mean(axis=0)
    scale = a.std(axis=0)
    scale[scale < 1e-8] = 1.0
    return dict(mean=mean.tolist(), scale=scale.tolist(), rows=len(a))


def normalize(x, stats, clip):
    m = np.asarray(stats["mean"], dtype=np.float64)
    s = np.asarray(stats["scale"], dtype=np.float64)
    require(x.shape[-1] == len(m) == len(s) and bool((s > 0).all()), "Normalization dimension/scale mismatch")
    return np.clip((x-m)/s, -clip, clip).astype(np.float32)


def step_features(method, tactile, robot, cfg):
    if method == "M0_prototype":
        return stats_features(tactile, cfg["statistics"]["trailing_window_ticks"])
    if method == "M1_prototype":
        return tactile
    require(method == "robot_diagnostic", f"Unexpected model {method}")
    return robot


def transform(x, method, stats, cfg):
    clip = cfg["training"]["range_clip_normalized"]
    u = normalize(x, stats, clip)
    if method != "M1_prototype":
        return u
    w = int(cfg["gru"]["window_ticks"])
    padding = normalize(np.asarray(cfg["gru"]["padding"],dtype=np.float32), stats, clip)
    padded = np.concatenate([np.tile(padding, (w-1, 1)), u], axis=0)
    v = np.lib.stride_tricks.sliding_window_view(padded, w, axis=0)
    return v.swapaxes(1, 2).copy(order="C")


class SmallGRU(nn.Module):
    def __init__(self, features, hidden):
        super().__init__()
        self.gru = nn.GRU(features, hidden, num_layers=1, batch_first=True, bidirectional=False)
        self.out = nn.Linear(hidden, 4)

    def forward(self, x):
        # Each finite causal window constructs its own zero hidden state.
        _, last = self.gru(x)
        return self.out(last[0])


def machine(method, width, cfg):
    if method == "M1_prototype":
        return SmallGRU(width, cfg["gru"]["hidden_size"])
    return nn.Linear(width, 4)


@torch.inference_mode()
def soft_predictions(model, x, batch):
    model.eval()
    t = torch.from_numpy(x)
    post = [torch.softmax(model(t[i:i+batch]), dim=1).numpy() for i in range(0,len(t),batch)]
    p = np.concatenate(post, axis=0)
    require(p.shape == (len(x), 4) and np.isfinite(p).all(), "Invalid model scores")
    return p


def fit_ml(method, training, validation, train_labels, val_labels, stats, seed, cfg, logfile):
    ctl = cfg["training"]
    start = time.monotonic()
    counts = np.asarray(support(train_labels), dtype=np.float32)
    weights = np.zeros(4, dtype=np.float32)
    present = counts > 0
    weights[present] = 1.0 / np.sqrt(counts[present])
    weights[present] /= weights[present].mean()
    require(bool(np.all(present)), "This training fold has a missing class")
    torch.manual_seed(seed)
    rng = np.random.default_rng(seed)
    model = machine(method, training.shape[-1], cfg)
    opt = torch.optim.AdamW(model.parameters(), lr=ctl["learning_rate"][method],
                            weight_decay=ctl["weight_decay"])
    criterion = nn.CrossEntropyLoss(weight=torch.from_numpy(weights))
    features = torch.from_numpy(training)
    targets = torch.from_numpy(train_labels)
    batch = ctl["batch_size"]
    selected_score = -math.inf
    selected_epoch, selected_state = None, None
    for epoch in range(1, ctl["max_epochs"]+1):
        model.train()
        order = rng.permutation(len(features))
        loss_by_sample = 0.0
        for i in range(0,len(features),batch):
            idx = torch.from_numpy(order[i:i+batch])
            opt.zero_grad(set_to_none=True)
            loss = criterion(model(features[idx]),targets[idx])
            loss.backward()
            opt.step()
            loss_by_sample += loss.item()*len(idx)
        val_scores = soft_predictions(model, validation, batch)
        val_pred = val_scores.argmax(axis=1)
        score = macro_f1(val_labels,val_pred)
        improved = score > selected_score+1e-12
        if improved:
            selected_epoch, selected_score = epoch, score
            selected_state = {k:v.detach().clone() for k,v in model.state_dict().items()}
        line(logfile,dict(method=method, epoch=epoch, nominal_weighted_train_loss=loss_by_sample/len(features),
                         nominal_validation_macro_f1=score, selected_to_date=bool(improved)))
        logfile.flush()
        if epoch-selected_epoch >= ctl["patience"]:
            break
    require(selected_state is not None,"No eligible validation checkpoint")
    return dict(method=method, state_dict=selected_state, train_only_normalization=stats, validation_macro_f1=selected_score,
                selected_epoch=selected_epoch, executed_epochs=epoch, train_class_weights=weights.tolist(),
                seed=seed, feature_dim=training.shape[-1], wall_s=time.monotonic()-start)


def rule(x, thresholds, ratio, hold_ticks, age_limit, use_hysteresis):
    valid = valid_rows(x, age_limit)
    threshold = np.asarray(thresholds, dtype=np.float64)
    if not use_hysteresis:
        bits = (x[:, :2] > threshold).astype(np.int64)
        return np.where(valid,bits[:,0]+2*bits[:,1],-1)
    out = np.full(len(x),-1,dtype=np.int64)
    on = np.zeros(2,dtype=bool)
    last_step = -(hold_ticks+2)
    for i,row in enumerate(x):
        if valid[i]:
            on = row[:2] > np.where(on,threshold*ratio,threshold)
            last_step = i
            out[i] = int(on[0]) + 2*int(on[1])
        elif i-last_step<=hold_ticks:
            out[i] = int(on[0]) + 2*int(on[1])
        else:
            on[:] = False
    return out


def select_rule(validation_x, validation_y, cfg, logfile):
    grid = cfg["r0"]
    quality = cfg["quality"]
    hold_ticks = int(round(100*quality["R0_audit_hold_s"]))
    val_target = np.concatenate(validation_y)
    picked = {}
    for method, hysteresis in (("R0_instant",False),("R0_quality",True)):
        best = -math.inf
        for threshold in grid["threshold_grid_relative"]:
            for ratio in grid["release_to_entry_ratio_grid"] if hysteresis else (1.0,):
                pred = np.concatenate([rule(x,[threshold,threshold],ratio,hold_ticks,
                                            quality["tactile_max_age_s"],hysteresis) for x in validation_x])
                score = macro_f1(val_target,pred)
                line(logfile,dict(method=method, threshold_relative=threshold,release_to_entry_ratio=ratio,
                                  validation_macro_f1=score))
                if score > best+1e-12:
                    best = score
                    picked[method] = dict(threshold_left_right_relative=[threshold,threshold], release_to_entry_ratio=ratio,
                                          audit_hold_ticks=hold_ticks if hysteresis else 0,
                                          validation_macro_f1=score)
    return picked


def train_fold(fold, groups, index, inp, cfg, cfg_digest, split_digest, output, logdir):
    trial_ids = {k:fold[k] for k in ("train","validation")}
    require(cfg["training_condition"]==cfg["validation_condition"]=="nominal","Dataset tuning must stay nominal")
    train_x,val_x = ([inp.tactile(t,"nominal") for t in trial_ids[k]] for k in ("train","validation"))
    train_robot,val_robot = ([inp.robot(t) for t in trial_ids[k]] for k in ("train","validation"))
    train_y,val_y = ([inp.labels(t) for t in trial_ids[k]] for k in ("train","validation"))
    require(all(len(x) == len(r) == len(y) for x,r,y in zip(train_x+val_x,train_robot+val_robot,train_y+val_y)),
            "Training input/label row alignment failure")
    y_training, y_validation = np.concatenate(train_y), np.concatenate(val_y)
    folder = output/"models"/fold["fold_id"]
    folder.mkdir(parents=True)
    metrics, norm = {}, {}
    with (logdir/(fold["fold_id"]+"_epochs.jsonl")).open("x",encoding="utf-8") as log:
        rule_params = select_rule(val_x,val_y,cfg,log)
        write(folder/"R0.json",dict(config_sha256=cfg_digest,split_sha256=split_digest,selected=rule_params))
        for im,method in enumerate(LEARNED):
            tr = [step_features(method,x,r,cfg) for x,r in zip(train_x,train_robot)]
            dv = [step_features(method,x,r,cfg) for x,r in zip(val_x,val_robot)]
            v = normalizer(tr)
            norm[method] = {**v,"training_trials":trial_ids["train"],"training_source_groups":groups["train"],
                            "included_conditions":["nominal"],"validation_or_test_rows_used":0}
            tr_tensor = np.concatenate([transform(x,method,v,cfg) for x in tr],axis=0)
            dv_tensor = np.concatenate([transform(x,method,v,cfg) for x in dv],axis=0)
            seed = cfg["training"]["seed"]+index*cfg["training"]["fold_seed_stride"]+im
            snap = fit_ml(method,tr_tensor,dv_tensor,y_training,y_validation,v,seed,cfg,log)
            snap.update(config_sha256=cfg_digest,split_sha256=split_digest,fold_id=fold["fold_id"],
                        training_trials=trial_ids["train"],validation_trials=trial_ids["validation"],
                        training_source_groups=groups["train"],validation_source_groups=groups["validation"],
                        test_rows_used=0)
            model_file = folder/(method+".pt")
            with model_file.open("xb") as f:
                torch.save(snap,f)
            metrics[method] = {k:v for k,v in snap.items() if k!="state_dict"}
    write(folder/"normalization.json",norm)
    selection = dict(fold_id=fold["fold_id"],nominal_training_classes=support(y_training),
                     nominal_validation_classes=support(y_validation),trial_selection=trial_ids,
                     source_group_selection=groups, no_test_input_for_selection=True,
                     methods=metrics,rule_params=rule_params)
    selection["model_artifacts"]={p.name:sha(p) for p in sorted(folder.iterdir()) if p.is_file()}
    write(folder/"selection.json",selection)
    print("Selected",fold["fold_id"],{m:(metrics[m]["selected_epoch"],round(metrics[m]["validation_macro_f1"],5))
                                      for m in LEARNED},flush=True)
    return selection


def read_models(model_root, fold, cfg, cfg_digest, split_digest):
    folder = model_root/"models"/fold["fold_id"]
    select = read(folder/"selection.json")
    require(select["trial_selection"]=={k:fold[k] for k in ("train","validation")} and
            select["no_test_input_for_selection"],"Selected checkpoint used wrong groups")
    for name,digest in select["model_artifacts"].items():
        require(sha(folder/name)==digest,"Model artifact digest mismatch "+name)
    fp=read(folder/"R0.json")
    require(fp["config_sha256"]==cfg_digest and fp["split_sha256"]==split_digest, "Rule frozen config mismatch")
    weights, model_ids = {}, {}
    for method in LEARNED:
        path=folder/(method+".pt")
        s=torch.load(path,map_location="cpu",weights_only=True)
        require(s["method"]==method and s["fold_id"]==fold["fold_id"] and s["test_rows_used"]==0 and
                s["config_sha256"]==cfg_digest and s["split_sha256"]==split_digest,"Checkpoint receipt mismatch")
        obj=machine(method,s["feature_dim"],cfg)
        obj.load_state_dict(s["state_dict"])
        weights[method]=(obj,s["train_only_normalization"])
        model_ids[method]=f"{fold['fold_id']}/{method}/{sha(path)[:16]}"
    for m in ALL[:2]:
        model_ids[m]=f"{fold['fold_id']}/{m}/{sha(folder/'R0.json')[:16]}"
    return fp["selected"],weights,model_ids


def infer(tactile, robot, rules, learned, cfg):
    """Feature-only inference, with fresh state for each independent input."""
    require(len(tactile)==len(robot), "Robot/tactile alignment mismatch")
    validity = valid_rows(tactile,cfg["quality"]["tactile_max_age_s"])
    result={}
    for method in ALL:
        if method in rules:
            p=rules[method]
            raw=rule(tactile,p["threshold_left_right_relative"],p["release_to_entry_ratio"],
                     p["audit_hold_ticks"],cfg["quality"]["tactile_max_age_s"],method=="R0_quality")
            scores=None
        else:
            model,transform_info=learned[method]
            s=step_features(method,tactile,robot,cfg)
            u=transform(s,method,transform_info,cfg)
            scores=soft_predictions(model,u,cfg["training"]["batch_size"])
            raw=scores.argmax(axis=1)
        accept=np.ones(len(raw),dtype=bool) if method=="robot_diagnostic" else validity
        gated=np.where(accept,raw,-1)
        result[method] = (raw,gated,scores)
    return result


def assert_predictions(a,b,idx):
    max_delta=0.0
    for method in ALL:
        for column in (0,1):
            require(bool(np.array_equal(a[method][column][idx],b[method][column])),
                    f"Prefix or reset class mismatch: {method}")
        left,right = a[method][2],b[method][2]
        if left is not None:
            delta = float(np.max(np.abs(left[idx]-right)))
            max_delta=max(max_delta,delta)
            require(delta<=2e-6,f"Prefix or reset score mismatch: {method} delta {delta:g}")
    return max_delta


def audit_inference(inp,fold,rules,learned,cfg):
    candidates=[]
    last_score=0.
    anchor=fold["test"][0]
    robot=inp.robot(anchor)
    for condition in cfg["test_conditions"]:
        x=inp.tactile(anchor,condition)
        full=infer(x,robot,rules,learned,cfg)
        lengths=sorted(set([1,min(len(x),49),min(len(x),50),min(len(x),51),max(1,len(x)//2),len(x)]))
        for n in lengths:
            got=infer(x[:n],robot[:n],rules,learned,cfg)
            last_score=max(last_score,assert_predictions(full,got,slice(0,n)))
        candidates.append(dict(trial_id=anchor,condition=condition,checked_prefix_lengths=lengths))
    second=fold["test"][1] if len(fold["test"])>1 else fold["validation"][0]
    ax=inp.tactile(anchor,"nominal")
    first_time=infer(ax,robot,rules,learned,cfg)
    infer(inp.tactile(second,"nominal"),inp.robot(second),rules,learned,cfg)
    repeat=infer(ax,robot,rules,learned,cfg)
    last_score=max(last_score,assert_predictions(first_time,repeat,slice(None)))
    return dict(fold_id=fold["fold_id"],prefix_consistent=True,raw_and_gated_class_exact=True,
                max_score_abs_diff=last_score,numerical_tolerance=2e-6,trial_reset_sequence=[anchor,second,anchor],
                reset_exact=True,checks=candidates)


def reason(x):
    if x[5] > 0:
        return "expired_tactile"
    if x[4] > 0:
        return "missing_tactile"
    return "invalid_tactile"


def publish_trial(path, x, t, source, delivery, inference, model_ids, cfg_short, cfg):
    path.parent.mkdir(parents=True,exist_ok=True)
    valid = valid_rows(x,cfg["quality"]["tactile_max_age_s"])
    with path.open("x",encoding="utf-8") as f:
        for i,clock in enumerate(t):
            quality = x[i]
            age = float(clock-source[i]) if math.isfinite(float(source[i])) and source[i]>=-1e-12 else None
            if age is not None:
                require(abs(age-quality[6])<2e-6 and float(delivery[i])<=float(clock)+1e-9,
                        "Audit-to-feature age or delivery mismatch")
            else:
                require(not valid[i],"Missing audited source exposed as valid feature")
            z={}
            for method,(raw,gated,score) in inference.items():
                raw_id,gated_id=int(raw[i]),int(gated[i])
                robot=method=="robot_diagnostic"
                scores = None if score is None else [round(float(v),8) for v in score[i]]
                age_s=round(age,12) if age is not None and not robot else None
                raw_scope=("causal_robot_diagnostic" if robot else
                           "current_tactile" if valid[i] else
                           "finite_historical_hold_audit_only" if method=="R0_quality" and raw_id>=0 else
                           "causal_model_candidate_audit_only" if raw_id>=0 else "unavailable")
                z[method]=dict(raw_state=raw_id if raw_id>=0 else None,
                               raw_state_scope=raw_scope,contact_state=STATES[gated_id] if gated_id>=0 else None,
                               contact_state_id=gated_id if gated_id>=0 else None,scores=scores,
                               score_calibrated=False,decision_valid=gated_id>=0,
                               reject_reason=None if gated_id>=0 else reason(quality),
                               left_input_valid=None if robot else bool(quality[2]),
                               right_input_valid=None if robot else bool(quality[3]),
                               input_age_s=age_s,decision_time_s=float(clock),model_version=model_ids[method],
                               config_version=cfg_short,slip={"value":None,"valid":False},
                               stability={"value":None,"valid":False})
            line(f,dict(decision_time_s=float(clock),methods=z))
    return dict(rows=len(t), sha256=sha(path), path=str(path))


def run(root, output, model_root, logdir, mode):
    cfg=read(root/CONFIG)
    split=read(root/SPLIT)
    freeze=read(root/FROZEN)
    code_hash=sha(Path(__file__).resolve())
    cfg_digest,split_digest=sha(root/CONFIG),sha(root/SPLIT)
    for name,h in ((str(CONFIG),cfg_digest),(str(SPLIT),split_digest),("scripts/train_replay.py",code_hash)):
        require(freeze["before_training"] and freeze["files"][name]==h,f"Frozen experiment protocol mismatch: {name}")
    require(tuple(cfg["allowed_tactile_columns"])==FEATURES and tuple(cfg["class_order"])==STATES,
            "Feature or class schema differs from frozen protocol")
    require(1<=len(split["folds"])<=3 and 1<=cfg["training"]["max_epochs"]<=30 and
            cfg["gru"]["layers"]==1 and cfg["gru"]["bidirectional"] is False and cfg["training"]["device"]=="cpu",
            "Requested model exceeds the frozen experiment bounds")
    torch.set_num_threads(cfg["training"]["torch_threads"])
    torch.set_num_interop_threads(1)
    torch.use_deterministic_algorithms(cfg["training"]["deterministic_algorithms"])
    inp=Inputs(root)
    trial_groups=split["trial_to_source_group"]
    fold_groups = [checked_fold(f,trial_groups) for f in split["folds"]]
    logdir.mkdir(parents=True,exist_ok=True)
    if mode in ("all","fit"):
        require(model_root==output,"Training requires checkpoints in the isolated output root")
        selections = [train_fold(f,g,i,inp,cfg,cfg_digest,split_digest,output,logdir)
                      for i,(f,g) in enumerate(zip(split["folds"],fold_groups))]
        write(output/"results/training_manifest.json",dict(status="TRAINED",folds=selections,
              training_config_sha256=cfg_digest,split_sha256=split_digest,script_sha256=code_hash,
              training_and_selection_conditions=["nominal"],python_torch_version=str(torch.__version__),
              numpy_version=np.__version__,independent_test_used_for_selection=False))
    if mode not in ("all","replay"):
        return
    predictions, audits = [], []
    for fold in split["folds"]:
        rules, learns, stamps = read_models(model_root,fold,cfg,cfg_digest,split_digest)
        audits.append(audit_inference(inp,fold,rules,learns,cfg))
        for trial in fold["test"]:
            robot=inp.robot(trial)
            for cond in cfg["test_conditions"]:
                x=inp.tactile(trial,cond)
                artifact=infer(x,robot,rules,learns,cfg)
                # Provenance clocks are read after prediction, and never passed to the feature interface.
                stamp,src,delivery=inp.clocks(trial,cond)
                require(len(stamp)==len(x),"Observed sequence and audit clock differ")
                p=output/"predictions"/fold["fold_id"]/cond/(trial+".jsonl")
                file=publish_trial(p,x,stamp,src,delivery,artifact,stamps,cfg_digest[:16],cfg)
                file["path"]=str(p.relative_to(output))
                file.update(fold_id=fold["fold_id"],condition=cond,trial_id=trial,source_group_id=trial_groups[trial],
                            observation_sha256=sha(inp.root/"observations"/cond/(trial+".npz")),
                            robot_observation_sha256=sha(inp.root/"robot"/(trial+".npz")),
                            decision_clock_sha256=sha(inp.root/"audit"/cond/(trial+".npz")))
                predictions.append(file)
    write(output/"audit/model_causality.json",dict(
        status="PASS",strictly_directional_gru=True,finite_history_ticks=cfg["gru"]["window_ticks"],
        no_hidden_state_shared_across_trials=True,folds=audits,freeze_sha256=sha(root/FROZEN),
        model_entry_fields=list(FEATURES),diagnostic_robot_restricted=True,all_replay_clocks_checked=True))
    write(output/"results/prediction_manifest.json",dict(
        status="REPLAYED_TEST_GROUPS",methods=list(ALL),class_order=list(STATES),clock="100 Hz abstract simulation",
        paths="relative to prediction output root",predictions=predictions,
        training_config_sha256=cfg_digest,split_sha256=split_digest,script_sha256=code_hash,
        training_manifest_sha256=sha(model_root/"results/training_manifest.json"),
        decisions=sum(f["rows"] for f in predictions),score_calibrated=False,real_controller_connected=False))
    print("Replayed",len(predictions),"held-out sequences with",sum(f["rows"] for f in predictions),"decisions.",flush=True)


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--root",type=Path,required=True)
    parser.add_argument("--mode",choices=("all","fit","replay"),default="all")
    parser.add_argument("--output-root","--output",dest="output",type=Path)
    parser.add_argument("--model-root",type=Path)
    parser.add_argument("--logdir",type=Path)
    opt=parser.parse_args()
    root=opt.root.resolve(strict=True)
    require(root.name.startswith(SOURCE_HEAD),"Expected independent SIM-E03-A data root")
    output=(opt.output or root).resolve()
    models=(opt.model_root or (root if opt.mode=="replay" else output)).resolve()
    logdir=(opt.logdir or output/"logs/training_cwd").resolve()
    require(output==root or root in output.parents,"Output must stay within the independent SIM-E03-A release")
    require(output in logdir.parents,"Training logs must remain within its isolated output root")
    run(root,output,models,logdir,opt.mode)


if __name__=="__main__":
    main()
