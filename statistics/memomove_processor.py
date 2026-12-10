#!/usr/bin/env python3
"""
Traitement, synchronisation, regroupement avec marges adaptatives et visualisation
des logs MemoMove (ROS 2).

Fonctionnalités :
1. Charge `detected_motion.jsonl` et `pose_keypoints.jsonl`.
2. Synchronise chaque prédiction de mouvement avec les keypoints correspondants (~10 FPS),
   y compris sur les frames où la confiance était légèrement sous le seuil de détection.
3. Regroupe les mouvements identiques consécutifs en segments temporels.
4. Ajoute une marge configurable avant le début (`--pre-margin`) et après la fin (`--post-margin`)
   des mouvements afin d'éviter qu'ils soient coupés trop tard/trop tôt, tout en minimisant
   le chevauchement entre mouvements proches (`--max-overlap`).
5. Exporte les mouvements reconstitués en JSON et génère les visualisations (frise + squelettes).
"""

import argparse
import json
import os
from dataclasses import asdict, dataclass, field
from typing import Any, Dict, List, Optional, Tuple

import matplotlib.animation as animation
import matplotlib.patches as mpatches
import matplotlib.pyplot as plt
import numpy as np


# Squelette COCO 17 keypoints (YOLOv8-pose)
COCO_KEYPOINT_NAMES = [
    "nez", "oeil_g", "oeil_d", "oreille_g", "oreille_d",
    "epaule_g", "epaule_d", "coude_g", "coude_d",
    "poignet_g", "poignet_d", "hanche_g", "hanche_d",
    "genou_g", "genou_d", "cheville_g", "cheville_d",
]

COCO_SKELETON_EDGES = [
    (0, 1), (0, 2), (1, 3), (2, 4),          # Tête
    (5, 6), (5, 11), (6, 12), (11, 12),      # Tronc
    (5, 7), (7, 9),                          # Bras gauche
    (6, 8), (8, 10),                         # Bras droit
    (11, 13), (13, 15),                      # Jambe gauche
    (12, 14), (14, 16),                      # Jambe droite
]


@dataclass
class SyncedFrame:
    """Une frame synchronisée combinant l'état mouvement et les keypoints associés."""
    frame_idx: int
    timestamp_unix: float
    elapsed_s: float
    kpts_timestamp_unix: Optional[float]
    sync_delta_ms: Optional[float]
    person_detected: bool
    confidence: float
    body_scale_px: float
    state: Dict[str, Any]
    state_label: str
    keypoints: List[List[float]] = field(default_factory=list)  # [[x, y, conf], ...]
    bbox: List[float] = field(default_factory=list)             # [x1, y1, x2, y2]
    is_margin: bool = False                                     # True si ajoutée par marge pré/post


@dataclass
class MovementSegment:
    """Regroupement de frames consécutives avec marges pré/post mouvement."""
    segment_id: int
    state_label: str
    state: Dict[str, Any]
    is_active_gesture: bool
    # Bornes étendues (avec marges appliquées)
    start_unix: float
    end_unix: float
    start_elapsed_s: float
    end_elapsed_s: float
    duration_s: float
    frame_count: int
    # Bornes strictes (noyau détecté par le classifieur sans marge)
    core_start_elapsed_s: float
    core_end_elapsed_s: float
    core_duration_s: float
    core_frame_count: int
    # Détail des marges et éventuels chevauchements résiduels
    pre_margin_applied_s: float
    post_margin_applied_s: float
    overlap_prev_s: float
    overlap_next_s: float
    mean_confidence: float
    frames: List[SyncedFrame] = field(default_factory=list)


def load_jsonl(filepath: str) -> List[Dict[str, Any]]:
    records = []
    with open(filepath, "r", encoding="utf-8") as f:
        for line_num, line in enumerate(f, start=1):
            line = line.strip()
            if not line:
                continue
            try:
                records.append(json.loads(line))
            except json.JSONDecodeError as e:
                print(f"[Attention] Ligne {line_num} ignorée dans {filepath}: {e}")
    return records


def parse_keypoints_record(record: Dict[str, Any]) -> Dict[str, Any]:
    """Extrait les détections depuis le message std_msgs/String de /vision/pose_keypoints."""
    raw_str = record.get("data", {}).get("data", "[]")
    try:
        detections = json.loads(raw_str) if isinstance(raw_str, str) else raw_str
    except json.JSONDecodeError:
        detections = []

    if not detections:
        return {
            "timestamp_unix": record["timestamp_unix"],
            "elapsed_s": record["elapsed_s"],
            "detections": [],
            "primary": None,
        }

    # Sélectionne la détection au score le plus élevé (joueur principal)
    primary = max(detections, key=lambda d: d.get("score", 0.0))
    return {
        "timestamp_unix": record["timestamp_unix"],
        "elapsed_s": record["elapsed_s"],
        "detections": detections,
        "primary": primary,
    }


def extract_motion_state(data: Dict[str, Any]) -> Tuple[Dict[str, Any], str]:
    """
    Construit la signature d'état du mouvement (en excluant les compteurs cumulatifs
    comme `count_67` qui ne doivent pas découper un mouvement continu).
    """
    detected = bool(data.get("person_detected", False))
    if not detected:
        state = {
            "person_detected": False,
            "orientation": "",
            "posture": "AUCUNE_DETECTION",
            "walk": "AUCUNE_DETECTION",
            "rotation": "AUCUNE_DETECTION",
            "game_move": 0,
            "dynamic_event": "",
            "is_67_active": False,
        }
        return state, "AUCUNE_DETECTION"

    state = {
        "person_detected": True,
        "orientation": data.get("orientation", "") or "INCONNUE",
        "posture": data.get("posture", "NEUTRE"),
        "walk": data.get("walk", "IMMOBILE"),
        "rotation": data.get("rotation", "AUCUNE"),
        "game_move": int(data.get("game_move", 0)),
        "dynamic_event": data.get("dynamic_event", ""),
        "is_67_active": bool(data.get("is_67_active", False)),
    }

    parts = [state["orientation"], state["posture"], state["walk"]]
    if state["rotation"] != "AUCUNE":
        parts.append(f"ROT:{state['rotation']}")
    if state["game_move"] != 0:
        parts.append(f"MOVE:{state['game_move']}")
    if state["dynamic_event"]:
        parts.append(f"EVT:{state['dynamic_event']}")
    if state["is_67_active"]:
        parts.append("67_ACTIVE")

    return state, " | ".join(parts)


def get_segment_priority(state: Dict[str, Any]) -> int:
    """
    Hiérarchise les états pour l'attribution intelligente des marges :
    - 0 : AUCUNE_DETECTION (aucune marge ajoutée)
    - 1 : Présence neutre/immobile (marge ajoutée sur le vide, cède la priorité aux gestes)
    - 2 : Mouvement / geste actif (posture != NEUTRE, marche, rotation, game_move, event, 67)
    """
    if not state.get("person_detected", False):
        return 0

    is_active = (
        state.get("posture", "NEUTRE") != "NEUTRE"
        or state.get("walk", "IMMOBILE") != "IMMOBILE"
        or state.get("rotation", "AUCUNE") != "AUCUNE"
        or int(state.get("game_move", 0)) != 0
        or bool(state.get("dynamic_event", ""))
        or bool(state.get("is_67_active", False))
    )
    return 2 if is_active else 1


def synchronize_topics(
    motion_records: List[Dict[str, Any]],
    kpts_records: List[Dict[str, Any]],
    max_sync_diff_s: float = 0.05,
) -> List[SyncedFrame]:
    """
    Associe chaque message de /vision/detected_motion au message de /vision/pose_keypoints
    le plus proche temporellement (à 10 FPS = 100 ms, tolérance par défaut = 50 ms).
    """
    parsed_kpts = [parse_keypoints_record(r) for r in kpts_records]
    parsed_kpts.sort(key=lambda r: r["timestamp_unix"])
    kpts_times = np.array([r["timestamp_unix"] for r in parsed_kpts], dtype=np.float64)

    synced_frames: List[SyncedFrame] = []

    for idx, m_rec in enumerate(sorted(motion_records, key=lambda r: r["timestamp_unix"])):
        m_ts = float(m_rec["timestamp_unix"])
        m_elapsed = float(m_rec["elapsed_s"])
        m_data = m_rec.get("data", {})

        state, state_label = extract_motion_state(m_data)

        matched_kpts = None
        delta_ms = None
        kpts_ts = None

        if len(kpts_times) > 0:
            nearest_idx = int(np.argmin(np.abs(kpts_times - m_ts)))
            diff_s = abs(kpts_times[nearest_idx] - m_ts)
            if diff_s <= max_sync_diff_s:
                matched_kpts = parsed_kpts[nearest_idx]
                kpts_ts = matched_kpts["timestamp_unix"]
                delta_ms = round((m_ts - kpts_ts) * 1000.0, 2)

        primary = matched_kpts["primary"] if matched_kpts else None
        keypoints = primary.get("kpts", []) if primary else []
        bbox = primary.get("box", []) if primary else []

        synced_frames.append(
            SyncedFrame(
                frame_idx=idx,
                timestamp_unix=m_ts,
                elapsed_s=m_elapsed,
                kpts_timestamp_unix=kpts_ts,
                sync_delta_ms=delta_ms,
                person_detected=bool(m_data.get("person_detected", False)),
                confidence=float(m_data.get("confidence", 0.0)),
                body_scale_px=float(m_data.get("body_scale_px", 0.0)),
                state=state,
                state_label=state_label,
                keypoints=keypoints,
                bbox=bbox,
                is_margin=False,
            )
        )

    return synced_frames


def smooth_short_dropouts(
    frames: List[SyncedFrame],
    max_dropout_frames: int = 0,
) -> List[SyncedFrame]:
    """
    Optionnel : comble les micro-pertes de détection (ex. 1 frame `AUCUNE_DETECTION`
    isolée entre deux séquences identiques à 10 FPS) tout en gardant les keypoints bruts.
    """
    if max_dropout_frames <= 0 or len(frames) < 3:
        return frames

    i = 0
    n = len(frames)
    while i < n:
        if frames[i].state_label == "AUCUNE_DETECTION":
            j = i
            while j < n and frames[j].state_label == "AUCUNE_DETECTION":
                j += 1
            gap_len = j - i
            if 0 < i and j < n and gap_len <= max_dropout_frames:
                prev_frame = frames[i - 1]
                next_frame = frames[j]
                if prev_frame.state_label == next_frame.state_label:
                    for k in range(i, j):
                        frames[k].state = dict(prev_frame.state)
                        frames[k].state_label = prev_frame.state_label
            i = j
        else:
            i += 1
    return frames


def _allocate_pair_margins(
    gap_frames: int,
    desired_post: int,
    desired_pre: int,
    max_overlap_frames: int,
    core_len_left: int,
    core_len_right: int,
) -> Tuple[int, int]:
    """
    Calcule la marge post du segment gauche et la marge pré du segment droit
    séparés par `gap_frames` frames intermédiaires :
    - Si l'espace est suffisant (`gap_frames >= desired_post + desired_pre`), attribue
      la totalité des marges souhaitées avec 0 chevauchement.
    - Sinon, partage équitablement l'espace libre sans chevauchement, puis autorise un
      chevauchement minimal borné par `max_overlap_frames` si la marge reste trop courte.
    """
    if gap_frames >= desired_post + desired_pre:
        return desired_post, desired_pre

    total_desired = desired_post + desired_pre
    if total_desired == 0:
        return 0, 0

    # Partage sans chevauchement proportionnel aux marges demandées
    base_post = int(round(gap_frames * (desired_post / total_desired)))
    base_post = max(0, min(gap_frames, base_post))
    base_pre = gap_frames - base_post

    # Chevauchement minimal contrôlé si les marges sans chevauchement sont inférieures à la cible
    missing_post = max(0, desired_post - base_post)
    missing_pre = max(0, desired_pre - base_pre)
    if max_overlap_frames <= 0 or (missing_post == 0 and missing_pre == 0):
        return base_post, base_pre

    # Empêche une marge d'engloutir plus de la moitié du noyau du voisin
    max_into_right = max(1, (core_len_right + 1) // 2)
    max_into_left = max(1, (core_len_left + 1) // 2)
    allowed_ov = min(max_overlap_frames, missing_post + missing_pre)

    add_post = min(missing_post, max_into_right, (allowed_ov + 1) // 2)
    add_pre = min(missing_pre, max_into_left, allowed_ov - add_post)

    # Redistribue le reste d'overlap autorisé si un côté était saturé
    rem = allowed_ov - (add_post + add_pre)
    if rem > 0:
        extra_post = min(missing_post - add_post, max_into_right - add_post, rem)
        add_post += extra_post
        rem -= extra_post
    if rem > 0:
        extra_pre = min(missing_pre - add_pre, max_into_left - add_pre, rem)
        add_pre += extra_pre

    return base_post + add_post, base_pre + add_pre


def group_consecutive_movements(
    synced_frames: List[SyncedFrame],
    fps: float = 10.0,
    max_dropout_frames: int = 0,
    pre_margin_s: float = 0.4,
    post_margin_s: float = 0.4,
    max_overlap_s: float = 0.1,
) -> List[MovementSegment]:
    """
    Regroupe les frames consécutives ayant exactement le même mouvement et ajoute
    des marges temporelles avant/après en minimisant les chevauchements.
    """
    if not synced_frames:
        return []

    frames = smooth_short_dropouts(synced_frames, max_dropout_frames=max_dropout_frames)
    n_frames = len(frames)
    frame_period = 1.0 / fps

    pre_frames = max(0, int(round(pre_margin_s * fps)))
    post_frames = max(0, int(round(post_margin_s * fps)))
    max_overlap_frames = max(0, int(round(max_overlap_s * fps)))

    # 1. Identification des noyaux stricts (indices [core_start, core_end] inclus)
    raw_groups: List[Dict[str, Any]] = []
    start_idx = 0
    for idx in range(1, n_frames):
        if frames[idx].state_label != frames[start_idx].state_label:
            raw_groups.append(
                {
                    "core_start": start_idx,
                    "core_end": idx - 1,
                    "priority": get_segment_priority(frames[start_idx].state),
                }
            )
            start_idx = idx
    raw_groups.append(
        {
            "core_start": start_idx,
            "core_end": n_frames - 1,
            "priority": get_segment_priority(frames[start_idx].state),
        }
    )

    for g in raw_groups:
        g["alloc_pre"] = 0
        g["alloc_post"] = 0

    # 2. Attribution des marges entre gestes actifs (Priorité 2)
    tier2_indices = [i for i, g in enumerate(raw_groups) if g["priority"] == 2]
    for pos, g_idx in enumerate(tier2_indices):
        g = raw_groups[g_idx]
        if pos == 0:
            g["alloc_pre"] = min(pre_frames, g["core_start"])
        if pos == len(tier2_indices) - 1:
            g["alloc_post"] = min(post_frames, n_frames - 1 - g["core_end"])

        if pos < len(tier2_indices) - 1:
            next_g = raw_groups[tier2_indices[pos + 1]]
            gap = next_g["core_start"] - g["core_end"] - 1
            alloc_post, alloc_pre = _allocate_pair_margins(
                gap_frames=gap,
                desired_post=post_frames,
                desired_pre=pre_frames,
                max_overlap_frames=max_overlap_frames,
                core_len_left=g["core_end"] - g["core_start"] + 1,
                core_len_right=next_g["core_end"] - next_g["core_start"] + 1,
            )
            g["alloc_post"] = alloc_post
            next_g["alloc_pre"] = alloc_pre

    # 3. Attribution des marges pour les segments neutres (Priorité 1)
    # Ils s'étendent librement sur le vide (Priorité 0), mais s'arrêtent aux gestes (Priorité 2)
    # pour ne pas parasiter un vrai mouvement.
    non_empty_indices = [i for i, g in enumerate(raw_groups) if g["priority"] >= 1]
    for pos, g_idx in enumerate(non_empty_indices):
        g = raw_groups[g_idx]
        if g["priority"] != 1:
            continue

        # Marge avant
        if pos == 0:
            g["alloc_pre"] = min(pre_frames, g["core_start"])
        else:
            prev_g = raw_groups[non_empty_indices[pos - 1]]
            gap_left = g["core_start"] - prev_g["core_end"] - 1
            if prev_g["priority"] == 2:
                # Laisse la priorité au geste précédent (0 chevauchement)
                g["alloc_pre"] = max(0, min(pre_frames, gap_left - prev_g["alloc_post"]))
            else:
                _, alloc_pre = _allocate_pair_margins(
                    gap_frames=gap_left,
                    desired_post=post_frames,
                    desired_pre=pre_frames,
                    max_overlap_frames=max_overlap_frames,
                    core_len_left=prev_g["core_end"] - prev_g["core_start"] + 1,
                    core_len_right=g["core_end"] - g["core_start"] + 1,
                )
                g["alloc_pre"] = alloc_pre

        # Marge après
        if pos == len(non_empty_indices) - 1:
            g["alloc_post"] = min(post_frames, n_frames - 1 - g["core_end"])
        else:
            next_g = raw_groups[non_empty_indices[pos + 1]]
            gap_right = next_g["core_start"] - g["core_end"] - 1
            if next_g["priority"] == 2:
                # Laisse la priorité au geste suivant (0 chevauchement)
                g["alloc_post"] = max(0, min(post_frames, gap_right - next_g["alloc_pre"]))
            else:
                alloc_post, _ = _allocate_pair_margins(
                    gap_frames=gap_right,
                    desired_post=post_frames,
                    desired_pre=pre_frames,
                    max_overlap_frames=max_overlap_frames,
                    core_len_left=g["core_end"] - g["core_start"] + 1,
                    core_len_right=next_g["core_end"] - next_g["core_start"] + 1,
                )
                g["alloc_post"] = alloc_post

    # 4. Construction des MovementSegment avec calcul des chevauchements résiduels
    ext_bounds: List[Tuple[int, int]] = []
    for g in raw_groups:
        ext_s = max(0, g["core_start"] - g["alloc_pre"])
        ext_e = min(n_frames - 1, g["core_end"] + g["alloc_post"])
        ext_bounds.append((ext_s, ext_e))

    segments: List[MovementSegment] = []
    for idx, g in enumerate(raw_groups):
        ext_s, ext_e = ext_bounds[idx]
        core_s, core_e = g["core_start"], g["core_end"]

        # Chevauchement éventuel avec les autres segments détectés (priorité >= 1)
        ov_prev_frames = 0
        ov_next_frames = 0
        if g["priority"] >= 1:
            for prev_i in range(idx - 1, -1, -1):
                if raw_groups[prev_i]["priority"] >= 1:
                    _, prev_ext_e = ext_bounds[prev_i]
                    ov_prev_frames = max(0, prev_ext_e - ext_s + 1)
                    break

            for next_i in range(idx + 1, len(raw_groups)):
                if raw_groups[next_i]["priority"] >= 1:
                    next_ext_s, _ = ext_bounds[next_i]
                    ov_next_frames = max(0, ext_e - next_ext_s + 1)
                    break

        seg_frames: List[SyncedFrame] = []
        for f_i in range(ext_s, ext_e + 1):
            base_f = frames[f_i]
            is_margin_frame = f_i < core_s or f_i > core_e
            seg_frames.append(
                SyncedFrame(
                    frame_idx=base_f.frame_idx,
                    timestamp_unix=base_f.timestamp_unix,
                    elapsed_s=base_f.elapsed_s,
                    kpts_timestamp_unix=base_f.kpts_timestamp_unix,
                    sync_delta_ms=base_f.sync_delta_ms,
                    person_detected=base_f.person_detected,
                    confidence=base_f.confidence,
                    body_scale_px=base_f.body_scale_px,
                    state=dict(base_f.state),
                    state_label=base_f.state_label,
                    keypoints=[list(kp) for kp in base_f.keypoints],
                    bbox=list(base_f.bbox),
                    is_margin=is_margin_frame,
                )
            )

        core_group = frames[core_s : core_e + 1]
        start_unix = seg_frames[0].timestamp_unix
        end_unix = seg_frames[-1].timestamp_unix + frame_period
        start_elapsed = seg_frames[0].elapsed_s
        end_elapsed = round(seg_frames[-1].elapsed_s + frame_period, 4)
        duration = round(end_elapsed - start_elapsed, 4)

        core_start_elapsed = core_group[0].elapsed_s
        core_end_elapsed = round(core_group[-1].elapsed_s + frame_period, 4)
        core_duration = round(core_end_elapsed - core_start_elapsed, 4)
        mean_conf = round(float(np.mean([f.confidence for f in core_group])), 4)

        segments.append(
            MovementSegment(
                segment_id=idx + 1,
                state_label=core_group[0].state_label,
                state=dict(core_group[0].state),
                is_active_gesture=(g["priority"] == 2),
                start_unix=start_unix,
                end_unix=end_unix,
                start_elapsed_s=start_elapsed,
                end_elapsed_s=end_elapsed,
                duration_s=duration,
                frame_count=len(seg_frames),
                core_start_elapsed_s=core_start_elapsed,
                core_end_elapsed_s=core_end_elapsed,
                core_duration_s=core_duration,
                core_frame_count=len(core_group),
                pre_margin_applied_s=round((core_s - ext_s) * frame_period, 4),
                post_margin_applied_s=round((ext_e - core_e) * frame_period, 4),
                overlap_prev_s=round(ov_prev_frames * frame_period, 4),
                overlap_next_s=round(ov_next_frames * frame_period, 4),
                mean_confidence=mean_conf,
                frames=seg_frames,
            )
        )

    return segments


def export_segments_json(segments: List[MovementSegment], output_path: str) -> None:
    """Sauvegarde les segments regroupés (avec marges et keypoints) au format JSON."""
    payload = {
        "total_segments": len(segments),
        "active_gesture_segments": sum(1 for s in segments if s.is_active_gesture),
        "segments": [asdict(s) for s in segments],
    }
    with open(output_path, "w", encoding="utf-8") as f:
        json.dump(payload, f, indent=2, ensure_ascii=False)


def plot_timeline(
    all_frames: List[SyncedFrame],
    segments: List[MovementSegment],
    output_img: str,
) -> None:
    """Génère une frise chronologique montrant les noyaux stricts et les marges étendues."""
    if not segments:
        return

    unique_labels = list(dict.fromkeys(s.state_label for s in segments))
    cmap = plt.get_cmap("tab10")
    color_map = {
        label: ("#d3d3d3" if label == "AUCUNE_DETECTION" else cmap(i % 10))
        for i, label in enumerate(unique_labels)
    }

    fig, (ax1, ax2) = plt.subplots(
        2, 1, figsize=(13, 6.5), sharex=True, gridspec_kw={"height_ratios": [2.2, 1.5]}
    )

    for seg in segments:
        col = color_map[seg.state_label]
        if seg.state_label == "AUCUNE_DETECTION":
            ax1.barh(
                y=0,
                width=seg.core_duration_s,
                left=seg.core_start_elapsed_s,
                height=0.45,
                color=col,
                edgecolor="#aaaaaa",
                linewidth=0.4,
            )
            continue

        y_row = 1 if seg.is_active_gesture else 0
        # 1. Fenêtre étendue (marges pré/post) en semi-transparent
        ax1.barh(
            y=y_row,
            width=seg.duration_s,
            left=seg.start_elapsed_s,
            height=0.62,
            color=col,
            alpha=0.35,
            edgecolor=col,
            linestyle="--",
            linewidth=1.0,
        )
        # 2. Noyau strict détecté en opaque
        ax1.barh(
            y=y_row,
            width=seg.core_duration_s,
            left=seg.core_start_elapsed_s,
            height=0.42,
            color=col,
            alpha=0.95,
            edgecolor="black",
            linewidth=0.7,
        )
        ax1.text(
            seg.start_elapsed_s + seg.duration_s / 2,
            y_row,
            f"#{seg.segment_id}",
            ha="center",
            va="center",
            fontsize=8,
            fontweight="bold",
        )

    legend_patches = [
        mpatches.Patch(color=color_map[lbl], label=lbl) for lbl in unique_labels
    ]
    ax1.legend(handles=legend_patches, loc="upper right", fontsize=8)
    ax1.set_yticks([0, 1])
    ax1.set_yticklabels(["Neutre / Vide", "Gestes actifs"])
    ax1.set_title("MemoMove — Regroupement des mouvements (plein = noyau, clair = marge pré/post)")
    ax1.grid(axis="x", linestyle="--", alpha=0.4)

    # Courbe de confiance et présence keypoints sur toutes les frames brutes
    times = [f.elapsed_s for f in all_frames]
    confs = [f.confidence for f in all_frames]
    has_kpts = [1.0 if len(f.keypoints) > 0 else 0.0 for f in all_frames]

    ax2.plot(times, confs, label="Confiance détection", color="#1f77b4", linewidth=1.5)
    ax2.scatter(
        times,
        has_kpts,
        label="Keypoints présents (1=Oui, 0=Non)",
        color="#ff7f0e",
        s=14,
        alpha=0.7,
    )
    ax2.set_ylim(-0.05, 1.1)
    ax2.set_xlabel("Temps écoulé (s)")
    ax2.set_ylabel("Score / Présence")
    ax2.legend(loc="upper right", fontsize=8)
    ax2.grid(True, linestyle="--", alpha=0.4)

    plt.tight_layout()
    plt.savefig(output_img, dpi=150)
    plt.close(fig)


def visualize_segment_skeletons(
    segment: MovementSegment,
    output_path: str,
    conf_threshold: float = 0.2,
    as_gif: bool = False,
) -> None:
    """
    Reconstitue et visualise les keypoints d'un segment regroupé (marges incluses) :
    - Si `as_gif=False` : superpose les postures (pointillés pour les marges pré/post,
      traits pleins pour le noyau du mouvement).
    - Si `as_gif=True` : génère une animation GIF frame par frame à 10 FPS.
    """
    valid_frames = [f for f in segment.frames if len(f.keypoints) == 17]
    if not valid_frames:
        print(f"[Info] Aucun keypoint exploitable pour le segment #{segment.segment_id}.")
        return

    all_xy = np.array([kp[:2] for f in valid_frames for kp in f.keypoints if kp[2] >= conf_threshold])
    if len(all_xy) == 0:
        all_xy = np.array([kp[:2] for f in valid_frames for kp in f.keypoints])

    pad = 25.0
    x_min, y_min = np.min(all_xy, axis=0) - pad
    x_max, y_max = np.max(all_xy, axis=0) + pad

    if not as_gif:
        fig, ax = plt.subplots(figsize=(6, 6))
        colors = plt.cm.viridis(np.linspace(0.15, 0.95, len(valid_frames)))

        for idx, (frame, col) in enumerate(zip(valid_frames, colors)):
            kpts = np.array(frame.keypoints)
            alpha = 0.30 + 0.70 * ((idx + 1) / len(valid_frames))
            ls = "--" if frame.is_margin else "-"
            lw = 1.4 if frame.is_margin else 2.3

            for i, j in COCO_SKELETON_EDGES:
                if kpts[i, 2] >= conf_threshold and kpts[j, 2] >= conf_threshold:
                    ax.plot(
                        [kpts[i, 0], kpts[j, 0]],
                        [kpts[i, 1], kpts[j, 1]],
                        color=col,
                        linestyle=ls,
                        linewidth=lw,
                        alpha=alpha,
                    )

            visible = kpts[:, 2] >= conf_threshold
            ax.scatter(
                kpts[visible, 0],
                kpts[visible, 1],
                color=col,
                s=18 if frame.is_margin else 30,
                alpha=alpha,
            )

        ax.set_xlim(x_min, x_max)
        ax.set_ylim(y_max, y_min)  # Axe Y inversé (coordonnées image)
        ax.set_aspect("equal")
        ax.set_title(
            f"Segment #{segment.segment_id} : {segment.state_label}\n"
            f"Fenêtre [{segment.start_elapsed_s:.2f}s -> {segment.end_elapsed_s:.2f}s] "
            f"(noyau [{segment.core_start_elapsed_s:.2f}s -> {segment.core_end_elapsed_s:.2f}s], "
            f"{len(valid_frames)}/{segment.frame_count} kpts)"
        )
        ax.set_xlabel("X (px)")
        ax.set_ylabel("Y (px)")
        ax.grid(True, linestyle=":", alpha=0.5)
        plt.tight_layout()
        plt.savefig(output_path, dpi=150)
        plt.close(fig)
    else:
        fig, ax = plt.subplots(figsize=(5, 5))

        def update(frame_i):
            ax.clear()
            f = valid_frames[frame_i]
            kpts = np.array(f.keypoints)
            phase = "MARGE" if f.is_margin else "NOYAU"
            line_style = "y--" if f.is_margin else "c-"
            for i, j in COCO_SKELETON_EDGES:
                if kpts[i, 2] >= conf_threshold and kpts[j, 2] >= conf_threshold:
                    ax.plot([kpts[i, 0], kpts[j, 0]], [kpts[i, 1], kpts[j, 1]], line_style, lw=2)
            vis = kpts[:, 2] >= conf_threshold
            ax.scatter(kpts[vis, 0], kpts[vis, 1], c="red", s=30, zorder=3)
            ax.set_xlim(x_min, x_max)
            ax.set_ylim(y_max, y_min)
            ax.set_aspect("equal")
            ax.set_title(
                f"{segment.state_label} [{phase}]\n"
                f"t = {f.elapsed_s:.2f}s (conf={f.confidence:.2f})"
            )

        ani = animation.FuncAnimation(fig, update, frames=len(valid_frames), interval=100)
        ani.save(output_path, writer="pillow", fps=10)
        plt.close(fig)


def main():
    parser = argparse.ArgumentParser(description="Traitement et visualisation MemoMove")
    parser.add_argument(
        "--session-dir",
        required=True,
        help="Dossier contenant detected_motion.jsonl et pose_keypoints.jsonl",
    )
    parser.add_argument("--fps", type=float, default=10.0, help="Fréquence d'inférence (défaut: 10 Hz)")
    parser.add_argument(
        "--pre-margin",
        type=float,
        default=0.4,
        help="Marge souhaitée avant le début du mouvement en secondes (défaut: 0.4s = 4 frames)",
    )
    parser.add_argument(
        "--post-margin",
        type=float,
        default=0.4,
        help="Marge souhaitée après la fin du mouvement en secondes (défaut: 0.4s = 4 frames)",
    )
    parser.add_argument(
        "--max-overlap",
        type=float,
        default=0.1,
        help="Chevauchement maximal toléré entre mouvements proches en secondes (défaut: 0.1s = 1 frame)",
    )
    parser.add_argument(
        "--max-dropout",
        type=int,
        default=0,
        help="Nombre max de frames vides isolées à lisser avant regroupement (défaut: 0)",
    )
    parser.add_argument("--gif", action="store_true", help="Générer aussi un GIF animé par segment actif")
    args = parser.parse_args()

    motion_path = os.path.join(args.session_dir, "detected_motion.jsonl")
    kpts_path = os.path.join(args.session_dir, "pose_keypoints.jsonl")
    out_dir = os.path.join(args.session_dir, "processed")
    os.makedirs(out_dir, exist_ok=True)

    motion_records = load_jsonl(motion_path)
    kpts_records = load_jsonl(kpts_path)

    synced = synchronize_topics(motion_records, kpts_records, max_sync_diff_s=0.05)
    segments = group_consecutive_movements(
        synced,
        fps=args.fps,
        max_dropout_frames=args.max_dropout,
        pre_margin_s=args.pre_margin,
        post_margin_s=args.post_margin,
        max_overlap_s=args.max_overlap,
    )

    print(
        f"=== Résumé de la session ({len(synced)} frames -> {len(segments)} segments | "
        f"marges -{args.pre_margin}s / +{args.post_margin}s, chevauchement max {args.max_overlap}s) ==="
    )
    for seg in segments:
        kpts_ok = sum(1 for f in seg.frames if len(f.keypoints) > 0)
        tag = "[GESTE]" if seg.is_active_gesture else "[BASE] "
        ov_info = ""
        if seg.overlap_prev_s > 0 or seg.overlap_next_s > 0:
            ov_info = f" | ov: -{seg.overlap_prev_s:.1f}s/+{seg.overlap_next_s:.1f}s"
        print(
            f"Seg #{seg.segment_id:02d} {tag} | "
            f"Étendu: {seg.start_elapsed_s:5.2f}s->{seg.end_elapsed_s:5.2f}s ({seg.duration_s:4.2f}s) | "
            f"Noyau: {seg.core_start_elapsed_s:5.2f}s->{seg.core_end_elapsed_s:5.2f}s | "
            f"kpts: {kpts_ok:2d}/{seg.frame_count:2d}{ov_info} | {seg.state_label}"
        )

    export_segments_json(segments, os.path.join(out_dir, "grouped_movements.json"))
    plot_timeline(synced, segments, os.path.join(out_dir, "timeline.png"))

    for seg in segments:
        if seg.state_label != "AUCUNE_DETECTION":
            png_path = os.path.join(out_dir, f"segment_{seg.segment_id:02d}_skeleton.png")
            visualize_segment_skeletons(seg, png_path, as_gif=False)
            if args.gif:
                gif_path = os.path.join(out_dir, f"segment_{seg.segment_id:02d}_replay.gif")
                visualize_segment_skeletons(seg, gif_path, as_gif=True)

    print(f"Fichiers générés dans : {out_dir}")


if __name__ == "__main__":
    main()
