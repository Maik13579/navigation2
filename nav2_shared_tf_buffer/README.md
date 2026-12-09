# Optional shared TF listener for Nav2

Set this before starting your composed Nav2 launch with one TF tree.

```bash
export NAV2_USE_SHARED_TF_BUFFER=true
```

When `NAV2_USE_SHARED_TF_BUFFER` is unset, Nav2 uses its per-manager buffers and existing filter callback dispatch. A value of `true` or `1` enables sharing for managers that start a dedicated TF listener.

The shared listener uses `/tf` and `/tf_static` by default. For namespaced bringup, set `NAV2_SHARED_TF_BUFFER_TF_TOPIC` and `NAV2_SHARED_TF_BUFFER_TF_STATIC_TOPIC` to absolute topic names such as `/robot1/tf` and `/robot1/tf_static`. The topic selection applies to the whole process. Run independent TF trees in separate processes when sharing is enabled.

The helper takes its clock mode and resolved `/clock` topic from the first consumer. Consumers with a different context, clock mode, or clock topic get a private buffer. Configure simulation time before lifecycle startup. Each Nav2 manager continues to publish transforms through its own node.

The library keeps a weak reference to the shared receiver. The last buffer reference releases the listener, timers, and helper node. In shared mode, Nav2 message filters deliver TF completions on the consumer's executor and clear their queued completions when reset. When a completion queue is full, the filter drops its oldest entry and keeps the new one.
