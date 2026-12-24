// Keeps the planner and the flight off the main thread.
import { request } from "./service.js";

onmessage = (e) => request(e.data, (m, transfer) => postMessage(m, transfer || []));
postMessage({ kind: "hello" });
