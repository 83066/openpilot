import SwiftUI

enum Theme {
  static let bgTop = Color(red: 0.04, green: 0.05, blue: 0.08)
  static let bgBottom = Color(red: 0.07, green: 0.09, blue: 0.14)
  static let card = Color(red: 0.10, green: 0.12, blue: 0.18).opacity(0.92)
  static let cardElevated = Color(red: 0.14, green: 0.17, blue: 0.24)
  static let border = Color.white.opacity(0.08)
  static let accent = Color(red: 0.16, green: 0.84, blue: 0.48)
  static let blue = Color(red: 0.25, green: 0.56, blue: 1.0)
  static let amber = Color(red: 0.98, green: 0.68, blue: 0.16)
  static let red = Color(red: 0.96, green: 0.30, blue: 0.34)
  static let textPrimary = Color(red: 0.96, green: 0.97, blue: 0.99)
  static let textSecondary = Color(red: 0.60, green: 0.66, blue: 0.76)

  static var backgroundGradient: some View {
    LinearGradient(colors: [bgTop, bgBottom], startPoint: .topLeading, endPoint: .bottomTrailing)
      .ignoresSafeArea()
  }
}

struct GlassCard<Content: View>: View {
  let content: Content
  init(@ViewBuilder content: () -> Content) {
    self.content = content()
  }

  var body: some View {
    content
      .padding(16)
      .background(
        RoundedRectangle(cornerRadius: 18, style: .continuous)
          .fill(Theme.card)
          .overlay(
            RoundedRectangle(cornerRadius: 18, style: .continuous)
              .stroke(Theme.border, lineWidth: 1)
          )
      )
  }
}

struct PillSegmentPicker: View {
  let options: [String]
  let selection: Int
  let onSelect: (Int) -> Void

  var body: some View {
    HStack(spacing: 4) {
      ForEach(Array(options.enumerated()), id: \.offset) { idx, title in
        Button {
          if idx != selection {
            onSelect(idx)
          }
        } label: {
          Text(title)
            .font(.system(size: 13, weight: idx == selection ? .semibold : .medium))
            .foregroundStyle(idx == selection ? .white : Theme.textSecondary)
            .padding(.horizontal, 11)
            .padding(.vertical, 7)
            .frame(minWidth: 44)
            .background(
              RoundedRectangle(cornerRadius: 9, style: .continuous)
                .fill(idx == selection ? Theme.blue : Color.clear)
            )
        }
        .buttonStyle(.plain)
      }
    }
    .padding(3)
    .background(
      RoundedRectangle(cornerRadius: 11, style: .continuous)
        .fill(Theme.bgTop.opacity(0.85))
    )
    .animation(.spring(response: 0.25, dampingFraction: 0.85), value: selection)
  }
}

struct StatusBadge: View {
  let text: String
  let color: Color
  var pulse: Bool = false
  @State private var animate = false

  var body: some View {
    HStack(spacing: 6) {
      Circle()
        .fill(color)
        .frame(width: 7, height: 7)
        .scaleEffect(pulse && animate ? 1.35 : 1.0)
        .opacity(pulse && animate ? 0.55 : 1.0)
        .onAppear {
          if pulse {
            withAnimation(.easeInOut(duration: 1.1).repeatForever(autoreverses: true)) {
              animate = true
            }
          }
        }
      Text(text)
        .font(.system(size: 12, weight: .semibold))
        .foregroundStyle(color)
    }
    .padding(.horizontal, 10)
    .padding(.vertical, 5)
    .background(Capsule().fill(color.opacity(0.15)))
  }
}
