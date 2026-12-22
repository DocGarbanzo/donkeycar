"""
The car loop analyzer: shows how data flows through vehicle memory between
the parts of a vehicle, and finds memory keys that nothing writes or that
nothing reads.

In each loop the vehicle runs its parts in order.  A part that reads a key
gets the value of the last part before it in the loop that writes the key.
If no part before it writes the key, it gets the value that a part after it
wrote in the previous loop.  If no part writes the key at all, it gets the
value set before the first loop, or None.

Some parts write into memory directly rather than through their outputs,
like the input controller events.  Such a part lists the key prefixes it
writes in a MEMORY_WRITES class attribute and those it reads in
MEMORY_READS.
"""
import logging
import os
from dataclasses import dataclass
from typing import Any

from donkeycar.assembly import factory
from donkeycar.assembly.builder import CarPlan, PartPlan

logger = logging.getLogger(__name__)

SAME_LOOP = 'same loop'
PREVIOUS_LOOP = 'previous loop'
DIRECT = 'written directly'
INITIAL = 'initial memory'
VEHICLE = 'vehicle'
NOT_WRITTEN = 'not written'
NOT_READ = 'not read'
# keys that the vehicle loop itself reads
VEHICLE_INPUTS = ('user/stop',)
# a part given to another part as an argument
USED_BY = 'used by'
COLORS = {SAME_LOOP: 'tab:blue', PREVIOUS_LOOP: 'tab:green',
          DIRECT: 'tab:purple', INITIAL: 'tab:gray', NOT_WRITTEN: 'tab:red',
          NOT_READ: 'tab:red', USED_BY: 'tab:orange'}


@dataclass(frozen=True)
class Link:
    """ One memory key going from the part that writes it to a reader. """
    writer: str
    reader: str
    key: str
    kind: str


@dataclass(frozen=True)
class PartInfo:
    """ What the analyzer needs to know about one part of the loop. """
    name: str
    reads: tuple[str, ...]
    outputs: tuple[str, ...]
    writes_prefixes: tuple[str, ...]
    reads_prefixes: tuple[str, ...]


def part_infos(plan: CarPlan) -> list[PartInfo]:
    """ The parts of the car plan in loop order. """
    return [part_info(plan, part) for part in plan.parts]


def part_info(plan: CarPlan, part: PartPlan) -> PartInfo:
    """ What a part reads and writes, through memory keys or directly. """
    condition = [part.run_condition] if part.run_condition else []
    made = factory.part_class(part.entry['type'])
    return PartInfo(part.name, tuple(part.inputs + condition),
                    tuple(part.outputs),
                    tuple(getattr(made, 'MEMORY_WRITES', ())),
                    tuple(getattr(made, 'MEMORY_READS', ())))


def matches(key: str, prefixes: tuple[str, ...]) -> bool:
    """ True if the key starts with one of the prefixes. """
    return any(key.startswith(p) for p in prefixes)


class CarLoopAnalyzer:
    """
    Finds the memory links between the parts of a vehicle and writes them
    as a report and as a PDF graph.
    """
    def __init__(self, plan: CarPlan) -> None:
        self.plan = plan
        self.parts = part_infos(plan)
        self.initial_keys = set(plan.initial_memory)
        self.links = self._find_links()

    def _find_links(self) -> list[Link]:
        links = []
        for index, info in enumerate(self.parts):
            links += [self._link_for(index, info.name, key)
                      for key in info.reads]
        last = len(self.parts)
        links += [self._link_for(last, VEHICLE, key) for key in
                  VEHICLE_INPUTS if self._has_writer(key)]
        links += self._direct_read_links()
        return links

    def _has_writer(self, key: str) -> bool:
        return any(key in p.outputs for p in self.parts)

    def _link_for(self, index: int, reader: str, key: str) -> Link:
        """ The link that delivers `key` to the reader at `index`. """
        before = [p for p in self.parts[:index] if key in p.outputs]
        if before:
            return Link(before[-1].name, reader, key, SAME_LOOP)
        after = [p for p in self.parts[index:] if key in p.outputs]
        if after:
            return Link(after[-1].name, reader, key, PREVIOUS_LOOP)
        direct = [p for p in self.parts if matches(key, p.writes_prefixes)]
        if direct:
            return Link(direct[0].name, reader, key, DIRECT)
        if key in self.initial_keys:
            return Link(INITIAL, reader, key, INITIAL)
        return Link(NOT_WRITTEN, reader, key, NOT_WRITTEN)

    def _direct_read_links(self) -> list[Link]:
        """ Outputs read by parts that read memory directly. """
        links = []
        for writer in self.parts:
            links += [Link(writer.name, reader.name, key, DIRECT)
                      for reader in self.parts if reader.reads_prefixes
                      for key in writer.outputs
                      if matches(key, reader.reads_prefixes)]
        return links

    def unwritten_inputs(self) -> list[Link]:
        """ Inputs and run conditions that no part writes. """
        return [link for link in self.links if link.kind == NOT_WRITTEN]

    def unread_outputs(self) -> list[tuple[str, str]]:
        """ Outputs as (part, key) whose value no part reads. """
        delivered = {(link.writer, link.key) for link in self.links}
        return [(p.name, key) for p in self.parts for key in p.outputs
                if (p.name, key) not in delivered]

    def report(self) -> str:
        """ A text report of the loop, its links and its problems. """
        lines = [f'Car loop of {self.plan.car_file}: '
                 f'{len(self.parts)} parts']
        for index, info in enumerate(self.parts):
            lines.append(f'{index:3d} {info.name}')
            lines += [f'      <- {link.key} from {link.writer} '
                      f'({link.kind})' for link in self.links
                      if link.reader == info.name]
        lines.append('Inputs that no part writes:')
        lines += [f'    {link.reader}: {link.key}'
                  for link in self.unwritten_inputs()] or ['    none']
        lines.append('Outputs that no part reads:')
        lines += [f'    {name}: {key}'
                  for name, key in self.unread_outputs()] or ['    none']
        lines.append('Parts that other parts get as an argument:')
        lines += [f'    {name}: {", ".join(users)}' for name, users in
                  self.plan.part_users().items()] or ['    none']
        return '\n'.join(lines)

    def write_pdf(self, path: str) -> str:
        """
        Draw the loop as a graph and write it to a PDF file.

        :param path: the PDF file to write
        :return:     the path written
        """
        from donkeycar.assembly.loop_plot import plot_loop
        figure = plot_loop(self)
        directory = os.path.dirname(os.path.abspath(path))
        os.makedirs(directory, exist_ok=True)
        figure.savefig(path)
        logger.info(f'Wrote car loop graph to {path}')
        return path
