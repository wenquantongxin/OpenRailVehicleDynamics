// Only the modelling service uses this adapter. Web builds still use normal HTTP.
type NativeHost = { postMessage(request: { route: string; json: string }): Promise<string> };
const bridge = (globalThis as typeof globalThis & {
  webkit?: { messageHandlers?: { orvd?: NativeHost } };
}).webkit?.messageHandlers?.orvd;
export const onDevice = !!bridge;

export async function requestHost(origin: string, route: string, json = ''): Promise<unknown> {
  if (bridge) return JSON.parse(await bridge.postMessage({ route, json }));
  const response = await fetch(origin + '/api/' + route, json
    ? { method: 'POST', headers: { 'Content-Type': 'application/json' }, body: json }
    : undefined);
  if (!response.ok) throw new Error(`the modelling server answered /api/${route} with HTTP ${response.status}`);
  return response.json();
}
