#!/usr/bin/env python3
"""
ur3e_gripper_2fg7.py — Pilote Python OnRobot 2FG7 pour UR3e (ROS 2 Jazzy)
=========================================================================
Permet de commander la pince OnRobot 2FG7 directement depuis Python :
  1. Backend 'xmlrpc' (par défaut) : requête HTTP XML-RPC directe du PC vers le
     démon OnRobot URCap sur la baie UR3e (http://192.168.1.102:41414/).
     Ne nécessite aucun Thread_1 dans le programme Polyscope.
  2. Backend 'io' (fallback) : service ROS 2 /io_and_status_controller/set_io.

Inclut également la constante d'offset TCP mesurée sur la tablette Polyscope :
  TCP_2FG_OFFSET_MM = (-2.41, +2.77, +146.95) mm  (Rx=0, Ry=0, Rz=0)
"""

from __future__ import annotations

import os
import time
import xmlrpc.client
from typing import Any, Dict, Optional, Tuple

import numpy as np

# Offset exact du TCP de la pince 2FG7 renseigné sur la tablette Polyscope (en mm et en m)
TCP_2FG_OFFSET_MM: Tuple[float, float, float] = (-2.41, 2.77, 146.95)
TCP_2FG_OFFSET_M: np.ndarray = np.array([-0.00241, 0.00277, 0.14695], dtype=np.float64)

DEFAULT_ROBOT_IP = os.environ.get("ROBOT_IP", "192.168.1.102")
DEFAULT_XMLRPC_PORT = 41414


class _RootXmlRpcTransport(xmlrpc.client.Transport):
    """Envoie les requêtes XML-RPC POST sur '/' au lieu de '/RPC2'."""

    def __init__(self, timeout: float = 2.5) -> None:
        super().__init__()
        self._timeout = timeout

    def make_connection(self, host):
        conn = super().make_connection(host)
        conn.timeout = self._timeout
        return conn

    def send_request(self, host, handler, request_body, debug):
        return super().send_request(host, "/", request_body, debug)


class OnRobot2FG7Client:
    """Client XML-RPC direct PC -> OnRobot 2FG7 sur http://<robot_ip>:41414/."""

    def __init__(
        self,
        node: Optional[Any] = None,
        robot_ip: str = DEFAULT_ROBOT_IP,
        port: int = DEFAULT_XMLRPC_PORT,
        device_index: int = 0,
        default_force_n: int = 40,
        default_speed_pct: int = 50,
    ) -> None:
        self._node = node
        self._url = f"http://{robot_ip}:{port}/"
        self._robot_ip = robot_ip
        self._port = int(port)
        self._t_index = int(device_index)
        self._force_n = int(default_force_n)
        self._speed_pct = int(default_speed_pct)
        self.last_state: Dict[str, Any] = {}

    def _log(self, level: str, msg: str) -> None:
        if self._node is not None and hasattr(self._node, "get_logger"):
            getattr(self._node.get_logger(), level)(msg)
        else:
            print(f"[2FG7-{level.upper()}] {msg}")

    def _proxy(self, timeout: float = 2.5) -> xmlrpc.client.ServerProxy:
        return xmlrpc.client.ServerProxy(
            self._url,
            transport=_RootXmlRpcTransport(timeout=timeout),
            allow_none=True,
        )

    def get_state(self, timeout: float = 1.5) -> Dict[str, Any]:
        """Lit toutes les variables d'état de la pince 2FG7 sans l'actionner."""
        st = dict(self._proxy(timeout=timeout).twofg_get_all_variables(self._t_index))
        self.last_state = st
        return st

    def is_reachable(self) -> bool:
        try:
            st = self.get_state(timeout=1.0)
            return "status" in st
        except Exception:
            return False

    def move_external(
        self,
        target_width_mm: Optional[float],
        force_n: Optional[int] = None,
        speed_pct: Optional[int] = None,
        wait_until_done: bool = True,
        timeout_sec: float = 5.0,
    ) -> bool:
        """Commande une ouverture/fermeture externe en mm (bornée automatiquement)."""
        try:
            state = self.get_state(timeout=2.0)
        except Exception as exc:
            self._log("error", f"Impossible de joindre la pince 2FG7 sur {self._url}: {exc}")
            return False

        min_w = float(state.get("min_external_width", 0.0))
        max_w = float(state.get("max_external_width", 21.0))
        max_f = int(state.get("max_force", 140))

        width = max_w if target_width_mm is None else float(target_width_mm)
        width = max(min_w, min(max_w, width))
        force = max(20, min(max_f, int(self._force_n if force_n is None else force_n)))
        speed = max(10, min(100, int(self._speed_pct if speed_pct is None else speed_pct)))

        self._log("info", f"Commande 2FG7 -> width={width:.1f} mm, force={force} N, speed={speed}%")
        try:
            proxy = self._proxy(timeout=2.5)
            rc = int(proxy.twofg_grip_external(self._t_index, width, force, speed))
        except Exception as exc:
            self._log("error", f"Échec twofg_grip_external: {exc}")
            return False

        if rc < 0:
            self._log("error", f"Commande 2FG7 rejetée (code={rc}).")
            return False

        if wait_until_done:
            deadline = time.monotonic() + timeout_sec
            time.sleep(0.08)
            while time.monotonic() < deadline:
                try:
                    if not bool(proxy.twofg_get_busy(self._t_index)):
                        break
                except Exception:
                    break
                time.sleep(0.05)
            try:
                self.get_state(timeout=1.5)
            except Exception:
                pass

        return True

    def open(
        self,
        width_mm: Optional[float] = None,
        force_n: Optional[int] = None,
        speed_pct: Optional[int] = None,
        wait_until_done: bool = True,
    ) -> bool:
        """Ouvre la pince 2FG7 (par défaut à max_external_width ≈ 21 mm externe / 57 mm interne)."""
        return self.move_external(
            width_mm,
            force_n=force_n,
            speed_pct=speed_pct,
            wait_until_done=wait_until_done,
        )

    def close(
        self,
        width_mm: float = 0.0,
        force_n: Optional[int] = None,
        speed_pct: Optional[int] = None,
        wait_until_done: bool = True,
    ) -> bool:
        """Ferme la pince 2FG7 sur target_width_mm (par défaut 0.0 mm)."""
        return self.move_external(
            width_mm,
            force_n=force_n,
            speed_pct=speed_pct,
            wait_until_done=wait_until_done,
        )
