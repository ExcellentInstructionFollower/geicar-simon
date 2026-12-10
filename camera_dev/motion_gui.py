#!/usr/bin/env python3
import threading
import tkinter as tk
import rclpy
from rclpy.node import Node
from interfaces.msg import DetectedMotion

# Mapping pour l'affichage humain du game_move
GAME_MOVES = {
    0: "AUCUN (NONE)",
    1: "AVANCER (FORWARD)",
    2: "RECULER (BACKWARD)",
    3: "GAUCHE (LEFT)",
    4: "DROITE (RIGHT)",
}


class MotionSubscriberNode(Node):
    def __init__(self, callback):
        super().__init__('motion_gui_viewer')
        self.callback = callback
        self.subscription = self.create_subscription(
            DetectedMotion,
            '/vision/detected_motion',
            self.listener_callback,
            10
        )

    def listener_callback(self, msg):
        self.callback(msg)


class MotionHUD:
    def __init__(self, root):
        self.root = root
        self.root.title("Geicar - Moniteur de Mouvements")
        self.root.geometry("1280x720")
        self.root.configure(bg="#1E293B")

        # Plein écran activé par défaut (F11 pour basculer, Echap pour quitter)
        self.fullscreen = True
        self.root.attributes("-fullscreen", True)
        self.root.bind("<F11>", self.toggle_fullscreen)
        self.root.bind("<Escape>", self.end_fullscreen)

        # Largeur dynamique pour le retour à la ligne automatique des textes géants
        screen_w = self.root.winfo_screenwidth()
        wrap_w = max(900, screen_w - 80)

        # --- BARRE SUPÉRIEURE (Statut détection + Confiance + Orientation) ---
        self.top_frame = tk.Frame(root, bg="#0F172A", pady=16, padx=24)
        self.top_frame.pack(fill="x")

        self.lbl_status = tk.Label(
            self.top_frame, text="EN ATTENTE DE ROS2...",
            font=("Helvetica", 28, "bold"), fg="#94A3B8", bg="#0F172A"
        )
        self.lbl_status.pack(side="left")

        self.lbl_meta = tk.Label(
            self.top_frame, text="Conf : 0% | Orient. : --",
            font=("Helvetica", 26, "bold"), fg="#CBD5E1", bg="#0F172A"
        )
        self.lbl_meta.pack(side="right")

        # --- ZONE CENTRALE (Affichage géant de la Posture & Mouvement) ---
        self.main_frame = tk.Frame(root, bg="#1E293B")
        self.main_frame.pack(expand=True, fill="both", padx=20, pady=10)

        self.lbl_posture_title = tk.Label(
            self.main_frame, text="POSTURE ACTUELLE",
            font=("Helvetica", 30, "bold"), fg="#94A3B8", bg="#1E293B"
        )
        self.lbl_posture_title.pack(pady=(10, 0))

        self.lbl_posture = tk.Label(
            self.main_frame, text="NEUTRE",
            font=("Helvetica", 125, "bold"), fg="#FFFFFF", bg="#1E293B",
            wraplength=wrap_w, justify="center"
        )
        self.lbl_posture.pack(expand=True)

        self.lbl_game_move = tk.Label(
            self.main_frame, text="COMMANDE : AUCUN",
            font=("Helvetica", 58, "bold"), fg="#38BDF8", bg="#1E293B",
            wraplength=wrap_w, justify="center"
        )
        self.lbl_game_move.pack(pady=(0, 15))

        # --- BANDEAU ÉVÉNEMENT DYNAMIQUE / GESTE 67 ---
        self.lbl_event = tk.Label(
            self.main_frame, text="",
            font=("Helvetica", 44, "bold"), fg="#FDE047", bg="#1E293B",
            wraplength=wrap_w, justify="center"
        )
        self.lbl_event.pack(pady=(0, 15))

        # --- BARRE INFÉRIEURE (Marche, Rotation, Compteur 67) ---
        self.bottom_frame = tk.Frame(root, bg="#0F172A", pady=18, padx=20)
        self.bottom_frame.pack(fill="x", side="bottom")

        self.lbl_walk = tk.Label(
            self.bottom_frame, text="MARCHE : IMMOBILE",
            font=("Helvetica", 28, "bold"), fg="#E2E8F0", bg="#0F172A"
        )
        self.lbl_walk.pack(side="left", expand=True)

        self.lbl_rot = tk.Label(
            self.bottom_frame, text="ROTATION : AUCUNE",
            font=("Helvetica", 28, "bold"), fg="#E2E8F0", bg="#0F172A"
        )
        self.lbl_rot.pack(side="left", expand=True)

        self.lbl_67 = tk.Label(
            self.bottom_frame, text="GESTE 67 : 0",
            font=("Helvetica", 28, "bold"), fg="#F472B6", bg="#0F172A"
        )
        self.lbl_67.pack(side="right", expand=True)

    def toggle_fullscreen(self, event=None):
        self.fullscreen = not self.fullscreen
        self.root.attributes("-fullscreen", self.fullscreen)

    def end_fullscreen(self, event=None):
        self.fullscreen = False
        self.root.attributes("-fullscreen", False)

    def update_ui(self, msg: DetectedMotion):
        """Met à jour l'interface depuis le thread principal Tkinter."""
        posture = msg.posture.strip() if msg.posture else "INCONNUE"
        walk = msg.walk.strip() if msg.walk else "IMMOBILE"
        rotation = msg.rotation.strip() if msg.rotation else "AUCUNE"
        dyn_event = msg.dynamic_event.strip() if msg.dynamic_event else ""
        move_str = GAME_MOVES.get(msg.game_move, f"CODE {msg.game_move}")

        # --- LOGIQUE DES COULEURS ---
        if not msg.person_detected:
            bg_color = "#334155"       # Gris ardoise (personne non détectée)
            status_text = "AUCUN JOUEUR DÉTECTÉ"
            status_fg = "#F87171"
        elif msg.is_67_active or msg.start_gesture:
            bg_color = "#7E22CE"       # Violet vif (geste spécial 67 actif)
            status_text = "GESTE 67 ACTIF !"
            status_fg = "#FDE047"
        elif posture not in ("NEUTRE", "INCONNUE", ""):
            bg_color = "#059669"       # Vert émeraude vif (Position active détectée)
            status_text = "MOUVEMENT ACTIF"
            status_fg = "#A7F3D0"
        elif walk not in ("IMMOBILE", "") or rotation not in ("AUCUNE", ""):
            bg_color = "#D97706"       # Orange ambré (Déplacement/Rotation en posture neutre)
            status_text = "DÉPLACEMENT DÉTECTÉ"
            status_fg = "#FEF3C7"
        else:
            bg_color = "#1E293B"       # Bleu nuit sobre (Posture NEUTRE)
            status_text = "JOUEUR DÉTECTÉ - NEUTRE"
            status_fg = "#4ADE80"

        # Application de la couleur de fond sur la zone principale
        self.root.configure(bg=bg_color)
        self.main_frame.configure(bg=bg_color)
        for widget in (self.lbl_posture_title, self.lbl_posture, self.lbl_game_move, self.lbl_event):
            widget.configure(bg=bg_color)

        # Mise à jour des textes
        self.lbl_status.configure(text=status_text, fg=status_fg)
        self.lbl_meta.configure(
            text=f"Conf : {int(msg.confidence * 100)}% | Orient. : {msg.orientation or '--'}"
        )

        # Affichage propre (remplace les underscores par des espaces)
        self.lbl_posture.configure(text=posture.replace("_", " "))
        self.lbl_game_move.configure(text=f"COMMANDE : {move_str}")

        if dyn_event:
            self.lbl_event.configure(text=f"⚡ {dyn_event.replace('_', ' ')} ⚡")
        else:
            self.lbl_event.configure(text="")

        self.lbl_walk.configure(text=f"MARCHE : {walk.replace('_', ' ')}")
        self.lbl_rot.configure(text=f"ROTATION : {rotation.replace('_', ' ')}")
        self.lbl_67.configure(text=f"GESTE 67 : {msg.count_67}")


def main():
    rclpy.init()
    root = tk.Tk()
    hud = MotionHUD(root)

    def on_msg_received(msg):
        root.after(0, hud.update_ui, msg)

    node = MotionSubscriberNode(on_msg_received)

    ros_thread = threading.Thread(target=rclpy.spin, args=(node,), daemon=True)
    ros_thread.start()

    try:
        root.mainloop()
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()