import SwiftUI
import WebKit

@main
struct ModelingApp: App {
    var body: some Scene {
        WindowGroup {
            ModelEditor()
                .preferredColorScheme(.light)
                .statusBarHidden()
                .background(Color(red: 0.933, green: 0.941, blue: 0.949).ignoresSafeArea())
        }
    }
}

private struct ModelEditor: UIViewRepresentable {
    func makeCoordinator() -> Coordinator { Coordinator() }

    func makeUIView(context: Context) -> WKWebView {
        let coordinator = context.coordinator
        let config = WKWebViewConfiguration()
        config.websiteDataStore = .nonPersistent()
        config.userContentController.addScriptMessageHandler(coordinator, contentWorld: .page, name: "orvd")
        if coordinator.checking,
           let script = Bundle.main.url(forResource: "ModelingChecks", withExtension: "js"),
           let code = try? String(contentsOf: script, encoding: .utf8) {
            config.userContentController.addUserScript(WKUserScript(source: code, injectionTime: .atDocumentStart, forMainFrameOnly: true))
        }
        let web = WKWebView(frame: .zero, configuration: config)
        web.navigationDelegate = coordinator
        web.allowsLinkPreview = false
        web.scrollView.contentInsetAdjustmentBehavior = .never
        web.scrollView.bounces = false
        web.scrollView.pinchGestureRecognizer?.isEnabled = false
        web.loadFileURL(coordinator.index, allowingReadAccessTo: coordinator.index.deletingLastPathComponent())
        return web
    }

    func updateUIView(_ view: WKWebView, context: Context) {}

    static func dismantleUIView(_ view: WKWebView, coordinator: Coordinator) {
        view.stopLoading()
        view.configuration.userContentController.removeScriptMessageHandler(forName: "orvd", contentWorld: .page)
        view.navigationDelegate = nil
    }

    @MainActor final class Coordinator: NSObject, WKScriptMessageHandlerWithReply, WKNavigationDelegate {
        let index = Bundle.main.bundleURL.appendingPathComponent("ModelingWeb/index.html")
        let checking = ProcessInfo.processInfo.arguments.contains("--check-modeling")
        let host: ModelingHost
        private let testFolder: URL?
        private let log = URL.cachesDirectory.appendingPathComponent("ModelingChecks.json")

        override init() {
            // A command-line test uses its own empty documents, results and scratch tree.
            let test = checking ? URL.temporaryDirectory.appendingPathComponent("UITest-" + UUID().uuidString) : nil
            testFolder = test
            host = ModelingHost(paths: Locations(root: Bundle.main.bundleURL.appendingPathComponent("ORVDData"),
                                                testFolder: test))
            super.init()
            if checking { try? Data(#"{"stage":"launch"}"#.utf8).write(to: log, options: .atomic) }
        }

        func webView(_ webView: WKWebView, decidePolicyFor action: WKNavigationAction,
                     decisionHandler: @escaping @MainActor @Sendable (WKNavigationActionPolicy) -> Void) {
            guard let url = action.request.url, action.targetFrame?.isMainFrame == true,
                  url.isFileURL, url.standardizedFileURL.path == index.standardizedFileURL.path else {
                decisionHandler(.cancel)
                return
            }
            decisionHandler(.allow)
        }

        func webViewWebContentProcessDidTerminate(_ webView: WKWebView) {
            // The model belongs to the native host. Reloading restores the editing session.
            webView.loadFileURL(index, allowingReadAccessTo: index.deletingLastPathComponent())
        }

        func userContentController(_ userContentController: WKUserContentController,
                                   didReceive message: WKScriptMessage,
                                   replyHandler: @escaping @MainActor @Sendable (Any?, String?) -> Void) {
            guard message.frameInfo.isMainFrame,
                  let origin = message.webView?.url, origin.isFileURL,
                  origin.standardizedFileURL.path == index.standardizedFileURL.path,
                  let request = message.body as? [String: String],
                  let route = request["route"], let body = request["json"] else {
                replyHandler(nil, "请用本机建模界面发送命令")
                return
            }
            if checking, route == "checks" {
                do {
                    try Data(body.utf8).write(to: log, options: .atomic)
                    if (try? object(body)["finished"] as? Bool) == true, let testFolder {
                        try? FileManager.default.removeItem(at: testFolder)
                    }
                    replyHandler("{}", nil)
                } catch { replyHandler(nil, error.localizedDescription) }
                return
            }
            Task {
                do { replyHandler(try await host.request(route: route, body: body), nil) }
                catch { replyHandler(nil, error.localizedDescription) }
            }
        }
    }
}
