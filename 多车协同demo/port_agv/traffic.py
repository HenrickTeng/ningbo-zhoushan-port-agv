"""路口互斥。对应课程里的交通管制：路口令牌，不是再做一个路径算法。"""

from __future__ import annotations

from typing import Dict, Optional


class IntersectionLocks:
    def __init__(self) -> None:
        self.owner: Dict[str, str] = {}

    def holder(self, intersection_id: str) -> Optional[str]:
        return self.owner.get(intersection_id)

    def request(self, intersection_id: str, robot_id: str) -> bool:
        current = self.owner.get(intersection_id)
        if current is None or current == robot_id:
            self.owner[intersection_id] = robot_id
            return True
        return False

    def yield_to(self, intersection_id: str, holder_id: str, waiter_id: str) -> None:
        """回库车把路口让给正在执行任务的车。"""
        if self.owner.get(intersection_id) == holder_id:
            self.owner[intersection_id] = waiter_id

    def release(self, intersection_id: str, robot_id: str) -> None:
        if self.owner.get(intersection_id) == robot_id:
            del self.owner[intersection_id]

    def release_all(self, robot_id: str) -> None:
        for key, value in list(self.owner.items()):
            if value == robot_id:
                del self.owner[key]

    def snapshot(self) -> Dict[str, str]:
        return dict(self.owner)
