// Render the existing ORVD three slashes and word mark for the home screen.
import AppKit
import ImageIO
let context = CGContext(data:nil,width:1024,height:1024,bitsPerComponent:8,bytesPerRow:0,
                         space:CGColorSpace(name:CGColorSpace.sRGB)!,bitmapInfo:CGImageAlphaInfo.noneSkipLast.rawValue)!
NSGraphicsContext.current = NSGraphicsContext(cgContext: context, flipped: false)
NSColor(srgbRed: 61/255, green: 75/255, blue: 90/255, alpha: 1).setFill()
NSBezierPath(rect: NSRect(x: 0,y: 0,width: 1024,height: 1024)).fill()
NSColor.white.setFill()
for x in [175, 354, 533] {
    let path = NSBezierPath()
    path.move(to: CGPoint(x: x, y: 436))
    path.line(to: CGPoint(x: x + 141,y: 436))
    path.line(to: CGPoint(x: x + 316,y: 848))
    path.line(to: CGPoint(x: x + 175,y: 848))
    path.close()
    path.fill()
}
let name = NSAttributedString(string:"ORVD",attributes:[.font:NSFont.systemFont(ofSize:220,weight:.bold),.foregroundColor:NSColor.white])
name.draw(at:CGPoint(x:(1024-name.size().width)/2, y:128))
let url = URL(fileURLWithPath:"Assets.xcassets/AppIcon.appiconset/Icon.png")
let output = CGImageDestinationCreateWithURL(url as CFURL,"public.png" as CFString,1,nil)!
CGImageDestinationAddImage(output,context.makeImage()!,nil)
precondition(CGImageDestinationFinalize(output))
