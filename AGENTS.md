# Host network safety (user requirement)

- Never disable, restart, or toggle Wi-Fi or another internet-facing network service.
- Never add, delete, or change a default route, DNS configuration, network service order, router/gateway, DHCP mode, or persistent interface address unless the user first approves the exact command and exact network service after being warned that connectivity may be interrupted.
- A request to connect to or troubleshoot lab hardware authorizes read-only diagnostics only. It does not authorize host network changes.
- Directly connected lab devices must not be configured with a router/gateway on the Mac-side interface. Never use the Mac interface's own address as its router.
- Do not run helpers that automatically choose an active network adapter and rewrite it. Identify an adapter by stable hardware identity and get explicit approval before any change.
- Prefer application-level device selection, a dedicated labeled adapter, or a temporary narrowly scoped route/interface setup that leaves the existing internet path untouched. Verify the default route and internet reachability before and after any explicitly approved change, and define rollback first.
