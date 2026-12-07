#!/usr/bin/env python3
"""Motor leve de Arvore de Comportamentos (Behavior Tree) reativa.

Implementa os blocos classicos de Behavior Trees (Colledanchise & Ogren / BT.CPP):
- Status: SUCCESS, FAILURE, RUNNING
- Blackboard: memoria compartilhada entre nos da arvore
- Sequence (com memoria): executa filhos em ordem; retoma do filho RUNNING
- ReactiveSelector (Fallback reativo): reavalia filhos de maior prioridade a cada tick;
  se um ramo prioritario assumir controle, interrompe (halt) o ramo inferior que estava RUNNING
- Retry: repete um filho ate N tentativas em caso de FAILURE
- Condition / Action: nos folha
"""

from enum import Enum
from typing import Callable, Dict, List, Optional


class Status(Enum):
    SUCCESS = 'SUCCESS'
    FAILURE = 'FAILURE'
    RUNNING = 'RUNNING'


class Blackboard:
    """Memoria compartilhada da Arvore de Comportamentos."""

    def __init__(self) -> None:
        self._data: Dict[str, object] = {}

    def set(self, key: str, value: object) -> None:
        self._data[key] = value

    def get(self, key: str, default: object = None) -> object:
        return self._data.get(key, default)

    def has(self, key: str) -> bool:
        return key in self._data


class BTNode:
    """Classe base para todos os nos da Arvore de Comportamentos."""

    def __init__(self, name: str) -> None:
        self.name = name
        self.last_status: Optional[Status] = None

    def tick(self, bb: Blackboard) -> Status:
        raise NotImplementedError

    def halt(self, bb: Blackboard) -> None:
        """Interrompe o no quando um ramo de maior prioridade assume o controle."""
        self.last_status = None

    def render(self, indent: int = 0) -> str:
        tag = self.last_status.value if self.last_status else 'IDLE'
        return f'{"  " * indent}- [{tag}] {self.name}'


class Condition(BTNode):
    """No folha que avalia uma condicao booleana sem efeitos colaterais."""

    def __init__(self, name: str, predicate: Callable[[Blackboard], bool]) -> None:
        super().__init__(name)
        self._predicate = predicate

    def tick(self, bb: Blackboard) -> Status:
        self.last_status = Status.SUCCESS if self._predicate(bb) else Status.FAILURE
        return self.last_status


class Action(BTNode):
    """No folha que executa uma acao (sincrona ou assincrona via RUNNING)."""

    def __init__(
        self,
        name: str,
        fn: Callable[[Blackboard], Status],
        on_halt: Optional[Callable[[Blackboard], None]] = None,
    ) -> None:
        super().__init__(name)
        self._fn = fn
        self._on_halt = on_halt

    def tick(self, bb: Blackboard) -> Status:
        self.last_status = self._fn(bb)
        return self.last_status

    def halt(self, bb: Blackboard) -> None:
        if self._on_halt is not None:
            self._on_halt(bb)
        super().halt(bb)


class Sequence(BTNode):
    """Sequencia com memoria: avanca nos filhos ate um falhar ou retornar RUNNING."""

    def __init__(self, name: str, children: List[BTNode]) -> None:
        super().__init__(name)
        self.children = children
        self._current_idx = 0

    def tick(self, bb: Blackboard) -> Status:
        while self._current_idx < len(self.children):
            child = self.children[self._current_idx]
            status = child.tick(bb)
            if status == Status.RUNNING:
                self.last_status = Status.RUNNING
                return Status.RUNNING
            if status == Status.FAILURE:
                self._current_idx = 0
                self.last_status = Status.FAILURE
                return Status.FAILURE
            self._current_idx += 1
        self._current_idx = 0
        self.last_status = Status.SUCCESS
        return Status.SUCCESS

    def halt(self, bb: Blackboard) -> None:
        for child in self.children:
            child.halt(bb)
        self._current_idx = 0
        super().halt(bb)

    def render(self, indent: int = 0) -> str:
        lines = [super().render(indent)]
        for child in self.children:
            lines.append(child.render(indent + 1))
        return '\n'.join(lines)


class ReactiveSelector(BTNode):
    """Fallback reativo: testa filhos em ordem de prioridade a cada tick.

    Se um filho de prioridade maior retornar SUCCESS ou RUNNING, todos os filhos
    seguintes sao interrompidos (halt), garantindo preempcao imediata (ex.: evento dinamico).
    """

    def __init__(self, name: str, children: List[BTNode]) -> None:
        super().__init__(name)
        self.children = children

    def tick(self, bb: Blackboard) -> Status:
        for idx, child in enumerate(self.children):
            status = child.tick(bb)
            if status != Status.FAILURE:
                for lower in self.children[idx + 1:]:
                    lower.halt(bb)
                self.last_status = status
                return status
        self.last_status = Status.FAILURE
        return Status.FAILURE

    def halt(self, bb: Blackboard) -> None:
        for child in self.children:
            child.halt(bb)
        super().halt(bb)

    def render(self, indent: int = 0) -> str:
        lines = [super().render(indent)]
        for child in self.children:
            lines.append(child.render(indent + 1))
        return '\n'.join(lines)


class Retry(BTNode):
    """Decorador que repete um filho ate max_attempts vezes em caso de FAILURE."""

    def __init__(self, name: str, child: BTNode, max_attempts: int = 3) -> None:
        super().__init__(name)
        self.child = child
        self.max_attempts = max(1, int(max_attempts))
        self._attempts = 0

    def tick(self, bb: Blackboard) -> Status:
        status = self.child.tick(bb)
        if status == Status.RUNNING:
            self.last_status = Status.RUNNING
            return Status.RUNNING
        if status == Status.SUCCESS:
            self._attempts = 0
            self.last_status = Status.SUCCESS
            return Status.SUCCESS
        self._attempts += 1
        if self._attempts < self.max_attempts:
            self.last_status = Status.RUNNING
            return Status.RUNNING
        self._attempts = 0
        self.last_status = Status.FAILURE
        return Status.FAILURE

    def halt(self, bb: Blackboard) -> None:
        self.child.halt(bb)
        self._attempts = 0
        super().halt(bb)

    def render(self, indent: int = 0) -> str:
        return f'{super().render(indent)}\n{self.child.render(indent + 1)}'
