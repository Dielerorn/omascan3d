import QtQuick
import QtQuick.Controls

// Explains whatever it is placed in, once the pointer has rested there a moment.
Item {
    id: tip
    property string text: ""
    anchors.fill: parent

    HoverHandler { id: hover }

    ToolTip {
        visible: hover.hovered && tip.text !== ""
        delay: 500
        width: Math.min(300, implicitWidth)
        contentItem: Label {
            text: tip.text
            wrapMode: Text.WordWrap
            color: "#f0f0f2"
            font.pixelSize: 12
        }
        background: Rectangle {
            color: "#2c2c2f"
            border.width: 1
            border.color: "#3a3a3e"
            radius: Math.min(4, theme.radius)
        }
    }
}
