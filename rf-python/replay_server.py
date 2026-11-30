"""Authoritative FastAPI replay of a Sionna RF dataset."""

import asyncio
from bisect import bisect_right
from concurrent.futures import ProcessPoolExecutor
from contextlib import asynccontextmanager, suppress
import json
import logging
import math
from multiprocessing import get_context
import os
from pathlib import Path
from time import monotonic
from typing import Annotated, Literal

from fastapi import FastAPI, HTTPException, WebSocket, WebSocketDisconnect
from pydantic import BaseModel, Field

logger = logging.getLogger(__name__)
Index = Annotated[int, Field(ge=0, strict=True)]


class Command(BaseModel):
    action: Literal["play", "pause", "seek", "select_antenna"]
    frame: Index | None = None
    antennaIndex: Index | None = None


def load_dataset(path):
    data = json.loads(path.read_text())
    n, g = data["numSamples"], data["numGrid"]
    if data["version"] != 1 or type(n) is not int or type(g) is not int or min(n, g) < 1:
        raise ValueError("Expected a version 1 RF dataset with samples and antennas")
    for key, length in (("sampleTimes", n), ("samplePositions", 3 * n),
                        ("sampleVelocities", 3 * n), ("gridPoints", 3 * g)):
        values = data[key]
        if len(values) != length or not all(math.isfinite(value) for value in values):
            raise ValueError(f"Invalid dataset field: {key}")
    times = data["sampleTimes"]
    if times[0] != 0 or any(b <= a for a, b in zip(times, times[1:])):
        raise ValueError("Sample times must start at zero and strictly increase")
    entries = data["entries"]
    if len(entries) != n * g or not all(isinstance(entry, dict) for entry in entries):
        raise ValueError("Expected one RF entry per antenna and replay sample")
    # Fail at startup if the bake produced NaN or Infinity in an RF metric.
    json.dumps(data, allow_nan=False)
    return data


class Replay:
    def __init__(self, data):
        self.data = data
        self.times = data["sampleTimes"]
        self.frame = 0
        self.grid = 0
        self.playing = False
        self.anchor = monotonic()
        self.offset = 0.0
        self.revision = 0
        self.generation = 0
        self.clients = set()
        self.solve_requested = asyncio.Event()
        self.live = None
        self.live_status = "disabled"

    def snapshot(self):
        data, frame, grid = self.data, self.frame, self.grid
        return {
            "type": "state",
            "revision": self.revision,
            "playing": self.playing,
            "frame": frame,
            "numSamples": data["numSamples"],
            "simulationTimeS": self.times[frame],
            "coordinateFrame": "unity_world_y_up_m",
            "dronePositionM": data["samplePositions"][3 * frame:3 * frame + 3],
            "droneVelocityMps": data["sampleVelocities"][3 * frame:3 * frame + 3],
            "antennaIndex": grid,
            "numAntennas": data["numGrid"],
            "antennaPositionM": data["gridPoints"][3 * grid:3 * grid + 3],
            "frequencyHz": data["frequencyHz"],
            "noiseDbm": data["noiseDbm"],
            "rf": data["entries"][grid * data["numSamples"] + frame],
            "liveStatus": self.live_status,
            "liveRf": self.live,
        }

    def publish(self, request_solve=True):
        self.revision += 1
        state = self.snapshot()
        for queue in self.clients:
            if queue.full():
                queue.get_nowait()
            queue.put_nowait(state)
        if request_solve:
            self.solve_requested.set()
        return state

    def advance(self, now):
        if not self.playing:
            return
        elapsed = self.offset + now - self.anchor
        frame = bisect_right(self.times, elapsed) - 1
        playing = frame < len(self.times) - 1
        if (frame, playing) != (self.frame, self.playing):
            self.frame, self.playing = frame, playing
            self.publish()

    def command(self, command):
        if command.action == "seek" and (
            command.frame is None or command.frame >= len(self.times)
        ):
            raise HTTPException(422, "seek requires a frame within the dataset")
        if command.action == "select_antenna" and (
            command.antennaIndex is None or command.antennaIndex >= self.data["numGrid"]
        ):
            raise HTTPException(422, "select_antenna requires an antennaIndex within the dataset")
        now = monotonic()
        self.advance(now)
        if command.action == "play" and not self.playing:
            if self.frame == len(self.times) - 1:
                raise HTTPException(409, "Seek to an earlier frame to play")
            self.anchor = now
            self.playing = True
        elif command.action == "pause" and self.playing:
            self.offset += now - self.anchor
            self.playing = False
        elif command.action == "seek":
            self.frame = command.frame
            self.offset = self.times[self.frame]
            self.anchor = now
            if self.frame == len(self.times) - 1:
                self.playing = False
            self.invalidate_live()
        elif command.action == "select_antenna":
            self.grid = command.antennaIndex
            self.invalidate_live()
        return self.publish()

    def invalidate_live(self):
        self.generation += 1
        self.live = None
        if self.live_status != "disabled":
            self.live_status = "pending"

    async def tick(self):
        while True:
            self.advance(monotonic())
            await asyncio.sleep(0.02)

    async def trace(self, pool):
        from live_rf import solve_frame

        previous = None
        while True:
            await self.solve_requested.wait()
            self.solve_requested.clear()
            target = self.generation, self.frame, self.grid
            if target == previous:
                continue
            previous = target
            generation, frame, grid = target
            source_revision = self.revision
            try:
                result = await asyncio.get_running_loop().run_in_executor(
                    pool, solve_frame, frame, grid)
                json.dumps(result, allow_nan=False)
            except Exception:
                logger.exception("Sionna failed for frame %d and antenna %d", frame, grid)
                if generation == self.generation:
                    self.live_status = "error"
                    self.live = None
                    self.publish(request_solve=False)
                continue
            if generation == self.generation:
                self.live_status = "ready"
                self.live = {**result, "sourceRevision": source_revision}
                self.publish(request_solve=False)


def create_app(dataset_path=None, live_dir=None, variant=None):
    @asynccontextmanager
    async def lifespan(app):
        path = Path(dataset_path or os.environ.get("RF_DATASET", "rf_dataset.json"))
        scene_dir = live_dir or os.environ.get("RF_LIVE_DIR")
        replay = Replay(load_dataset(path))
        app.state.replay = replay
        app.state.solver = None
        tasks = []
        pool = None
        try:
            if scene_dir:
                from live_rf import open_solver

                pool = ProcessPoolExecutor(max_workers=1, mp_context=get_context("spawn"))
                inputs = {key: replay.data[key] for key in
                          ("numSamples", "gridPoints", "samplePositions",
                           "sampleVelocities", "sampleTimes")}
                app.state.solver = await asyncio.get_running_loop().run_in_executor(
                    pool, open_solver, scene_dir, inputs, variant or os.environ.get("RF_VARIANT"))
                replay.live_status = "pending"
                replay.solve_requested.set()
                tasks.append(asyncio.create_task(replay.trace(pool)))
            tasks.append(asyncio.create_task(replay.tick()))
            yield
        finally:
            for task in tasks:
                task.cancel()
            await asyncio.gather(*tasks, return_exceptions=True)
            if pool is not None:
                await asyncio.to_thread(pool.shutdown, cancel_futures=True)

    app = FastAPI(title="Unity Drone RF Replay", lifespan=lifespan)

    @app.get("/health")
    async def health():
        return {"status": "ready", "liveStatus": app.state.replay.live_status,
                "solver": app.state.solver}

    @app.get("/v1/replay/state")
    async def state():
        return app.state.replay.snapshot()

    @app.post("/v1/replay/commands")
    async def commands(command: Command):
        return app.state.replay.command(command)

    @app.websocket("/v1/replay/events")
    async def events(socket: WebSocket):
        replay = app.state.replay
        queue = asyncio.Queue(maxsize=1)
        await socket.accept()
        replay.clients.add(queue)
        queue.put_nowait(replay.snapshot())

        async def send():
            while True:
                await asyncio.wait_for(socket.send_json(await queue.get()), timeout=5)

        async def receive():
            async for _ in socket.iter_text():
                pass

        tasks = [asyncio.create_task(send()), asyncio.create_task(receive())]
        try:
            done, _ = await asyncio.wait(tasks, return_when=asyncio.FIRST_COMPLETED)
            for task in done:
                task.result()
        except (WebSocketDisconnect, TimeoutError):
            with suppress(WebSocketDisconnect, RuntimeError):
                await socket.close()
        finally:
            replay.clients.discard(queue)
            for task in tasks:
                task.cancel()
            await asyncio.gather(*tasks, return_exceptions=True)

    return app


app = create_app()
