#!/usr/bin/env python3
# Copyright 2026 Provizio Ltd.
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.
"""Subcommand-driven tests for the lifecycle of the Python request/response API.

ServiceClient: wait_for_service and request() giving up on a service that never matches (and
request() matching afresh after such a timeout), close() cancelling the requests still waiting
for a match or a response -- from the event loop's thread, from another thread, and after the
loop has closed -- and the endpoints going when the client is garbage collected. Also the
argument checks that ServiceClient, Service and request() share. Each case runs in-process, on
a domain and service names of its own, and is its own ctest entry."""

import asyncio
import gc
import inspect
import os
import sys
import threading
import time
import traceback
from typing import Callable, Dict, List

import provizio_dds
import provizio_test_domain

TIMEOUT_SCALE = float(os.environ.get("PROVIZIO_DDS_TEST_TIMEOUT_SCALE", "1") or "1")
MATCH_TIMEOUT_SEC = 15.0 * TIMEOUT_SCALE

_failures: List[str] = []


def expect(condition: bool, description: str) -> bool:
    """Records a failure unless the condition holds, and returns the condition."""
    if not condition:
        print(f"FAIL: {description}")
        _failures.append(description)
    return condition


def _make_client(participant, name: str, **kwargs) -> provizio_dds.ServiceClient:
    """A ServiceClient of Int32 requests and Int64 responses on the given service name."""
    return provizio_dds.ServiceClient(
        participant,
        provizio_dds.Int32PubSubType,
        provizio_dds.Int64PubSubType,
        provizio_dds.Int64,
        service_name=name,
        **kwargs,
    )


def _make_service(participant, name: str, answer: bool = True) -> provizio_dds.Service:
    """A Service on the given name answering x with x * x, or never answering at all."""

    def handle(request):
        if not answer:
            raise provizio_dds.Service.IgnoreRequest()
        response = provizio_dds.Int64()
        response.data(request.data() * request.data())
        return response

    return provizio_dds.Service(
        participant,
        provizio_dds.Int32PubSubType,
        provizio_dds.Int32,
        provizio_dds.Int64PubSubType,
        handle,
        service_name=name,
    )


def _int32(value: int) -> provizio_dds.Int32:
    """An Int32 message holding the value."""
    message = provizio_dds.Int32()
    message.data(value)
    return message


async def _wait_until(condition: Callable[[], bool], timeout_sec: float) -> bool:
    """Polls the condition on the event loop until it holds or the timeout elapses."""
    deadline = time.monotonic() + timeout_sec
    while not condition():
        if time.monotonic() > deadline:
            return False
        await asyncio.sleep(0.02)
    return True


async def _pending_request(client: provizio_dds.ServiceClient) -> asyncio.Task:
    """Starts a request to a matched service that never answers, and returns it once sent."""
    expect(
        await client.wait_for_service(timeout_sec=MATCH_TIMEOUT_SEC, stable_matches_period_sec=0.2),
        "the never-answering service did not match",
    )
    task = asyncio.get_running_loop().create_task(client.request(_int32(3)))
    sent = await _wait_until(lambda: len(client._pending) == 1, MATCH_TIMEOUT_SEC)
    expect(sent, "the request was never sent")
    return task


async def _cancelled(task: asyncio.Task) -> bool:
    """Returns True if the task ends cancelled, within the match timeout."""
    try:
        await asyncio.wait_for(task, MATCH_TIMEOUT_SEC)
    except asyncio.CancelledError:
        return True
    except asyncio.TimeoutError:
        return False
    return False


async def test_requires_topic_or_service_name() -> None:
    """Without a service name, both topic names are required -- as a ValueError, which python -O
    cannot strip, from all three of ServiceClient, Service and request()."""
    participant = provizio_dds.make_domain_participant(provizio_test_domain.random_test_domain())
    common = dict(request_pub_sub_type=provizio_dds.Int32PubSubType,
                  response_pub_sub_type=provizio_dds.Int64PubSubType)
    constructors = {
        "ServiceClient": lambda **names: provizio_dds.ServiceClient(
            participant, response_data_type=provizio_dds.Int64, **common, **names),
        "Service": lambda **names: provizio_dds.Service(
            participant, request_data_type=provizio_dds.Int32,
            handle_request_function=lambda request: None, **common, **names),
    }
    for label, construct in constructors.items():
        for names, missing in (({}, "request_topic_name"),
                               ({"request_topic_name": "rq/x"}, "response_topic_name")):
            try:
                construct(**names)
            except ValueError as error:
                expect(missing in str(error), f"{label}: the error lacks {missing}: {error}")
            except Exception as error:  # noqa: BLE001 -- the wrong exception is the failure
                expect(False, f"{label} without {missing}: {type(error).__name__}: {error}")
            else:
                expect(False, f"{label} without {missing} was accepted")
    for names, missing in (({}, "request_topic_name"),
                           ({"request_topic_name": "rq/x"}, "response_topic_name")):
        try:
            await provizio_dds.request(
                participant, response_data_type=provizio_dds.Int64, request_data=_int32(1),
                **common, **names)
        except ValueError as error:
            expect(missing in str(error), f"request(): the error does not name {missing}: {error}")
        except Exception as error:  # noqa: BLE001 -- the wrong exception is the failure
            expect(False, f"request() without {missing}: {type(error).__name__}: {error}")
        else:
            expect(False, f"request() without {missing} was accepted")


async def test_wait_for_service_times_out() -> None:
    """wait_for_service returns False once its timeout elapses with no service."""
    participant = provizio_dds.make_domain_participant(provizio_test_domain.random_test_domain())
    client = _make_client(participant, "test_service_client_wait_times_out")

    started = time.monotonic()
    ready = await client.wait_for_service(timeout_sec=0.5)
    elapsed = time.monotonic() - started

    expect(ready is False, f"wait_for_service returned {ready!r} with no service")
    expect(elapsed < MATCH_TIMEOUT_SEC, f"wait_for_service took {elapsed:.1f} s for 0.5 s")


async def test_request_matches_afresh_after_a_timeout() -> None:
    """A request that gave up waiting for the service does not leave the next one failing: once
    the service is up, a later request matches and is answered."""
    participant = provizio_dds.make_domain_participant(provizio_test_domain.random_test_domain())
    name = "test_service_client_retry"
    client = _make_client(participant, name, service_match_timeout_sec=0.5,
                          stable_matches_period_sec=0.2)
    try:
        await client.request(_int32(4))
    except provizio_dds.ServiceMatchingTimeoutError:
        pass
    else:
        expect(False, "the request was answered although no service existed")

    service = _make_service(participant, name)
    try:
        response = None
        deadline = time.monotonic() + MATCH_TIMEOUT_SEC
        while response is None and time.monotonic() < deadline:
            try:
                response = await asyncio.wait_for(client.request(_int32(4)), MATCH_TIMEOUT_SEC)
            except provizio_dds.ServiceMatchingTimeoutError:
                continue  # each attempt polls afresh; the service may still be matching
        expect(response is not None and response.data() == 16,
               f"expected 16 once the service is up, got {response and response.data()}")
    finally:
        service.stop()


async def test_close_cancels_requests() -> None:
    """close() cancels a request still waiting for the service to match and one waiting for its
    response; afterwards request() is refused and close() does nothing."""
    participant = provizio_dds.make_domain_participant(provizio_test_domain.random_test_domain())
    unmatched = _make_client(participant, "test_service_client_close_unmatched")
    waiting_for_match = asyncio.get_running_loop().create_task(unmatched.request(_int32(1)))
    await asyncio.sleep(0.2)
    unmatched.close()
    expect(await _cancelled(waiting_for_match), "the request awaiting a match was not cancelled")

    name = "test_service_client_close_pending"
    service = _make_service(participant, name, answer=False)
    try:
        client = _make_client(participant, name)
        waiting_for_response = await _pending_request(client)
        client.close()
        expect(await _cancelled(waiting_for_response), "the request awaiting a response survived")
        expect(client._pending == [], f"pending requests left after close(): {client._pending}")
        try:
            await client.request(_int32(2))
        except RuntimeError as error:
            expect("closed" in str(error), f"unexpected message: {error}")
        else:
            expect(False, "a closed client accepted a request")
        client.close()  # idempotent
    finally:
        service.stop()


async def test_close_from_another_thread() -> None:
    """close() called on another thread hands the cancellation to the event loop's thread."""
    participant = provizio_dds.make_domain_participant(provizio_test_domain.random_test_domain())
    name = "test_service_client_close_thread"
    service = _make_service(participant, name, answer=False)
    try:
        client = _make_client(participant, name)
        waiting_for_response = await _pending_request(client)
        closer = threading.Thread(target=client.close)
        closer.start()
        closer.join()
        expect(await _cancelled(waiting_for_response), "the request survived close() on a thread")
    finally:
        service.stop()


def test_close_after_the_loop_closed() -> None:
    """A client whose event loop has closed can still be closed, which releases its endpoints."""
    participant = provizio_dds.make_domain_participant(provizio_test_domain.random_test_domain())

    async def make() -> provizio_dds.ServiceClient:
        return _make_client(participant, "test_service_client_loop_closed")

    client = asyncio.run(make())
    client.close()
    expect(client._request_publisher is None and client._response_subscriber is None,
           "close() after the loop closed kept the endpoints")
    client.close()


async def test_released_on_garbage_collection() -> None:
    """Dropping the last reference to a client releases its endpoints: a subscriber of its request
    topic stops matching its publisher."""
    participant = provizio_dds.make_domain_participant(provizio_test_domain.random_test_domain())
    request_topic = "rq/test_service_client_gcRequest"
    observer = provizio_dds.Subscriber(
        participant, request_topic, provizio_dds.Int32PubSubType, provizio_dds.Int32,
        lambda data: None, reliability_kind=provizio_dds.RELIABLE_RELIABILITY_QOS,
    )
    client = provizio_dds.ServiceClient(
        participant, provizio_dds.Int32PubSubType, provizio_dds.Int64PubSubType,
        provizio_dds.Int64, request_topic_name=request_topic,
        response_topic_name="rr/test_service_client_gcReply",
    )

    def matched_publishers() -> int:
        return observer.get_num_matched_publishers(0.1, 0.0)

    expect(await _wait_until(lambda: matched_publishers() == 1, MATCH_TIMEOUT_SEC),
           "the observer never matched the client's request publisher")

    del client
    gc.collect()

    expect(await _wait_until(lambda: matched_publishers() == 0, MATCH_TIMEOUT_SEC),
           "the client's request publisher outlived the client")


async def test_request_publish_failure() -> None:
    """A request the publisher fails to write raises RequestPublishError rather than waiting."""
    participant = provizio_dds.make_domain_participant(provizio_test_domain.random_test_domain())
    name = "test_service_client_publish_failure"
    service = _make_service(participant, name)
    try:
        client = _make_client(participant, name, stable_matches_period_sec=0.2)
        ready = await client.wait_for_service(
            timeout_sec=MATCH_TIMEOUT_SEC, stable_matches_period_sec=0.2
        )
        expect(ready, "the service did not match")
        client._request_publisher.publish = lambda *args, **kwargs: False
        try:
            await asyncio.wait_for(client.request(_int32(5)), MATCH_TIMEOUT_SEC)
        except provizio_dds.RequestPublishError:
            pass
        else:
            expect(False, "a failed publish did not raise RequestPublishError")
        expect(client._pending == [], "a request that was never sent was left pending")
        client.close()
    finally:
        service.stop()


_SUBCOMMANDS: Dict[str, Callable] = {
    "requires_topic_or_service_name": test_requires_topic_or_service_name,
    "wait_for_service_times_out": test_wait_for_service_times_out,
    "request_matches_afresh_after_a_timeout": test_request_matches_afresh_after_a_timeout,
    "close_cancels_requests": test_close_cancels_requests,
    "close_from_another_thread": test_close_from_another_thread,
    "close_after_the_loop_closed": test_close_after_the_loop_closed,
    "released_on_garbage_collection": test_released_on_garbage_collection,
    "request_publish_failure": test_request_publish_failure,
}


def main() -> int:
    """Runs the subcommand named on the command line."""
    if len(sys.argv) < 2 or sys.argv[1] not in _SUBCOMMANDS:
        print(f"usage: {sys.argv[0]} <{'|'.join(_SUBCOMMANDS)}>", file=sys.stderr)
        return 1
    test = _SUBCOMMANDS[sys.argv[1]]
    try:
        if inspect.iscoroutinefunction(test):
            asyncio.run(test())
        else:
            test()
    except Exception:  # noqa: BLE001 -- surface any unexpected error as a failure
        traceback.print_exc()
        return 1
    print(f"{sys.argv[1]}: {'PASS' if not _failures else 'FAIL'}")
    return 0 if not _failures else 1


if __name__ == "__main__":
    sys.exit(main())
