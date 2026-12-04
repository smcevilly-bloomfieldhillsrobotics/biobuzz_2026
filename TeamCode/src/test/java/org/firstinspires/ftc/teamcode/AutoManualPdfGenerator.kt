package org.firstinspires.ftc.teamcode

import com.pedropathing.math.Pose
import java.io.ByteArrayOutputStream
import java.io.File
import java.nio.charset.StandardCharsets
import java.util.Locale
import java.util.zip.Deflater
import kotlin.math.cos
import kotlin.math.roundToInt
import kotlin.math.sin

/**
 * Pure-Kotlin, zero-dependency Vector PDF 1.4 generator for `BioBuzz_Autonomous_Manual.pdf`
 * and `BioBuzz_Autonomous_Manual_Comprehensive.pdf`.
 *
 * Renders crisp vector field maps, true-scale `17.5" x 17.0"` (+`3.0"` scoop) robot polygons,
 * closed-loop 4-cycle trajectories, and searchable WinAnsi typography directly from live
 * [BioBuzzFieldGeometry], [AutoRoutePlanner], [UniversalAutoProgram], and [AutoSimulationEngine].
 */
object AutoManualPdfGenerator {

    // Virtual layout grid: 1530 x 1980 units -> exact 0.4x mapping to US Letter (612 x 792 pt)
    private const val PAGE_W = 1530
    private const val PAGE_H = 1980
    private const val MARGIN = 68
    private const val PT_SCALE = 0.4

    private data class Rgb(val r: Int, val g: Int, val b: Int, val a: Int = 255) {
        fun withAlpha(alpha: Int) = Rgb(r, g, b, alpha.coerceIn(0, 255))
    }

    private enum class FontFace(val pdfAlias: String, val bold: Boolean, val mono: Boolean) {
        SANS("F1", bold = false, mono = false),
        SANS_BOLD("F2", bold = true, mono = false),
        MONO("F3", bold = false, mono = true),
        MONO_BOLD("F4", bold = true, mono = true)
    }

    private data class FontSpec(val face: FontFace, val size: Int) {
        val ascent: Int get() = (size * 0.78).roundToInt()
        val descent: Int get() = (size * 0.22).roundToInt()
        val height: Int get() = size

        fun stringWidth(text: String): Int {
            val norm = normalizeWinAnsiText(text)
            if (face.mono) {
                return (norm.length * size * 0.60).roundToInt()
            }
            var units = 0.0
            val boldBump = if (face.bold) 0.035 else 0.0
            for (ch in norm) {
                val w = when (ch) {
                    ' ', '.', ',', ':', ';', '!', '|', '\'', '`', 'i', 'l', 'I', 'j' -> 0.28
                    '-', '(', ')', '[', ']', '{', '}', 'f', 'r', 't', '/' -> 0.35
                    'c', 's', 'v', 'x', 'y', 'z', 'J', '?', '*', '"' -> 0.50
                    in '0'..'9', 'a', 'b', 'd', 'e', 'g', 'h', 'k', 'n', 'o', 'p', 'q', 'u', '#', '$', '+', '<', '=', '>' -> 0.56
                    'w', 'A', 'B', 'C', 'D', 'E', 'F', 'G', 'H', 'K', 'L', 'N', 'O', 'P', 'Q', 'R', 'S', 'T', 'U', 'V', 'X', 'Y', 'Z', '&' -> 0.68
                    'm', 'M', 'W', '%', '@' -> 0.86
                    else -> 0.56
                }
                units += (w + if (ch == ' ') 0.0 else boldBump)
            }
            return (units * size).roundToInt()
        }
    }

    private fun fontSans(bold: Boolean, size: Int) =
        FontSpec(if (bold) FontFace.SANS_BOLD else FontFace.SANS, size)

    private fun fontMono(bold: Boolean = true, size: Int) =
        FontSpec(if (bold) FontFace.MONO_BOLD else FontFace.MONO, size)

    private val C_BG = Rgb(248, 250, 252)
    private val C_WHITE = Rgb(255, 255, 255)
    private val C_BORDER = Rgb(203, 213, 225)
    private val C_NAVY = Rgb(15, 23, 42)
    private val C_SLATE = Rgb(51, 65, 85)
    private val C_MUTED = Rgb(100, 116, 139)
    private val C_RED = Rgb(220, 38, 38)
    private val C_BLUE = Rgb(37, 99, 235)
    private val C_GREEN = Rgb(22, 163, 74)
    private val C_AMBER = Rgb(217, 119, 6)
    private val C_AMBER_SOFT = Rgb(254, 243, 199)
    private val C_PURPLE = Rgb(124, 58, 237)
    private val C_TEAL = Rgb(13, 148, 136)

    data class FourCycleSummary(
        val redSweep: AutoSimulationEngine.SimulationResult,
        val blueSweep: AutoSimulationEngine.SimulationResult,
        val totalFourCycleRuns: Int,
        val fullFourShotCount: Int,
        val minFinishSec: Double,
        val maxFinishSec: Double
    )

    private class PdfCanvas {
        private val sb = StringBuilder(32_768)
        private var lastAlphaStep = 20 // 20 * 5% = 100%

        private fun px(x: Double): String = fmt(x * PT_SCALE)
        private fun py(y: Double): String = fmt((PAGE_H - y) * PT_SCALE)
        private fun ps(s: Double): String = fmt(s * PT_SCALE)
        private fun fmt(v: Double): String = String.format(Locale.US, "%.2f", v)

        private fun applyAlpha(alpha255: Int) {
            val step = ((alpha255.coerceIn(0, 255) / 255.0) * 20.0).roundToInt().coerceIn(1, 20)
            if (step != lastAlphaStep) {
                lastAlphaStep = step
                sb.append("/GS").append(step * 5).append(" gs\n")
            }
        }

        private fun setFill(c: Rgb) {
            applyAlpha(c.a)
            sb.append(
                String.format(
                    Locale.US,
                    "%.3f %.3f %.3f rg\n",
                    c.r / 255.0, c.g / 255.0, c.b / 255.0
                )
            )
        }

        private fun setStroke(c: Rgb, widthUnits: Double, dashUnits: Pair<Double, Double>? = null) {
            applyAlpha(c.a)
            sb.append(
                String.format(
                    Locale.US,
                    "%.3f %.3f %.3f RG %s w 1 J 1 j ",
                    c.r / 255.0, c.g / 255.0, c.b / 255.0, ps(widthUnits)
                )
            )
            if (dashUnits == null) {
                sb.append("[] 0 d\n")
            } else {
                sb.append("[${ps(dashUnits.first)} ${ps(dashUnits.second)}] 0 d\n")
            }
        }

        fun fillRect(x: Number, y: Number, w: Number, h: Number, fill: Rgb) {
            setFill(fill)
            val xd = x.toDouble()
            val yd = y.toDouble()
            val wd = w.toDouble()
            val hd = h.toDouble()
            sb.append("${px(xd)} ${py(yd + hd)} ${ps(wd)} ${ps(hd)} re f\n")
        }

        fun strokeRect(x: Number, y: Number, w: Number, h: Number, stroke: Rgb, lineWidth: Double = 1.8, dash: Pair<Double, Double>? = null) {
            setStroke(stroke, lineWidth, dash)
            val xd = x.toDouble()
            val yd = y.toDouble()
            val wd = w.toDouble()
            val hd = h.toDouble()
            sb.append("${px(xd)} ${py(yd + hd)} ${ps(wd)} ${ps(hd)} re S\n")
        }

        private fun emitRoundRectPath(x: Double, y: Double, w: Double, h: Double, r: Double) {
            val rad = r.coerceAtMost(minOf(w, h) * 0.5).coerceAtLeast(0.0)
            if (rad <= 0.1) {
                sb.append("${px(x)} ${py(y + h)} ${ps(w)} ${ps(h)} re ")
                return
            }
            val k = 0.55228475 * rad
            // Clockwise in top-down space:
            sb.append("${px(x + rad)} ${py(y)} m ")
            sb.append("${px(x + w - rad)} ${py(y)} l ")
            sb.append("${px(x + w - rad + k)} ${py(y)} ${px(x + w)} ${py(y + rad - k)} ${px(x + w)} ${py(y + rad)} c ")
            sb.append("${px(x + w)} ${py(y + h - rad)} l ")
            sb.append("${px(x + w)} ${py(y + h - rad + k)} ${px(x + w - rad + k)} ${py(y + h)} ${px(x + w - rad)} ${py(y + h)} c ")
            sb.append("${px(x + rad)} ${py(y + h)} l ")
            sb.append("${px(x + rad - k)} ${py(y + h)} ${px(x)} ${py(y + h - rad + k)} ${px(x)} ${py(y + h - rad)} c ")
            sb.append("${px(x)} ${py(y + rad)} l ")
            sb.append("${px(x)} ${py(y + rad - k)} ${px(x + rad - k)} ${py(y)} ${px(x + rad)} ${py(y)} c h ")
        }

        fun fillRoundRect(x: Number, y: Number, w: Number, h: Number, r: Number, fill: Rgb) {
            setFill(fill)
            emitRoundRectPath(x.toDouble(), y.toDouble(), w.toDouble(), h.toDouble(), r.toDouble())
            sb.append("f\n")
        }

        fun strokeRoundRect(x: Number, y: Number, w: Number, h: Number, r: Number, stroke: Rgb, lineWidth: Double = 1.8) {
            setStroke(stroke, lineWidth, null)
            emitRoundRectPath(x.toDouble(), y.toDouble(), w.toDouble(), h.toDouble(), r.toDouble())
            sb.append("S\n")
        }

        fun drawLine(x1: Number, y1: Number, x2: Number, y2: Number, stroke: Rgb, lineWidth: Double = 1.8, dash: Pair<Double, Double>? = null) {
            setStroke(stroke, lineWidth, dash)
            sb.append("${px(x1.toDouble())} ${py(y1.toDouble())} m ${px(x2.toDouble())} ${py(y2.toDouble())} l S\n")
        }

        fun fillCircle(cx: Number, cy: Number, radius: Number, fill: Rgb) {
            setFill(fill)
            val x = cx.toDouble()
            val y = cy.toDouble()
            val r = radius.toDouble()
            val k = 0.55228475 * r
            sb.append("${px(x + r)} ${py(y)} m ")
            sb.append("${px(x + r)} ${py(y + k)} ${px(x + k)} ${py(y + r)} ${px(x)} ${py(y + r)} c ")
            sb.append("${px(x - k)} ${py(y + r)} ${px(x - r)} ${py(y + k)} ${px(x - r)} ${py(y)} c ")
            sb.append("${px(x - r)} ${py(y - k)} ${px(x - k)} ${py(y - r)} ${px(x)} ${py(y - r)} c ")
            sb.append("${px(x + k)} ${py(y - r)} ${px(x + r)} ${py(y - k)} ${px(x + r)} ${py(y)} c h f\n")
        }

        fun drawPolygon(pts: List<Pair<Double, Double>>, fill: Rgb?, stroke: Rgb?, lineWidth: Double = 2.2) {
            if (pts.isEmpty()) return
            if (fill != null) {
                setFill(fill)
                sb.append("${px(pts[0].first)} ${py(pts[0].second)} m ")
                for (i in 1 until pts.size) sb.append("${px(pts[i].first)} ${py(pts[i].second)} l ")
                sb.append("h f\n")
            }
            if (stroke != null) {
                setStroke(stroke, lineWidth, null)
                sb.append("${px(pts[0].first)} ${py(pts[0].second)} m ")
                for (i in 1 until pts.size) sb.append("${px(pts[i].first)} ${py(pts[i].second)} l ")
                sb.append("h S\n")
            }
        }

        fun drawPolyline(pts: List<Pair<Double, Double>>, stroke: Rgb, lineWidth: Double = 3.0, dash: Pair<Double, Double>? = null) {
            if (pts.size < 2) return
            setStroke(stroke, lineWidth, dash)
            sb.append("${px(pts[0].first)} ${py(pts[0].second)} m ")
            for (i in 1 until pts.size) sb.append("${px(pts[i].first)} ${py(pts[i].second)} l ")
            sb.append("S\n")
        }

        fun drawString(text: String, x: Number, baselineY: Number, font: FontSpec, color: Rgb) {
            if (text.isEmpty()) return
            setFill(color)
            val hex = encodeWinAnsiHex(text)
            sb.append("BT /${font.face.pdfAlias} ${ps(font.size.toDouble())} Tf ${px(x.toDouble())} ${py(baselineY.toDouble())} Td <$hex> Tj ET\n")
        }

        fun toContentBytes(): ByteArray = sb.toString().toByteArray(StandardCharsets.ISO_8859_1)
    }

    private fun normalizeWinAnsiText(raw: String): String {
        val sb = StringBuilder(raw.length + 8)
        for (ch in raw) {
            when (ch) {
                '…' -> sb.append("...")
                '↔' -> sb.append("<->")
                '→' -> sb.append("->")
                else -> sb.append(ch)
            }
        }
        return sb.toString()
    }

    private fun encodeWinAnsiHex(raw: String): String {
        val norm = normalizeWinAnsiText(raw)
        val hex = StringBuilder(norm.length * 2)
        val digits = "0123456789ABCDEF"
        for (ch in norm) {
            val code = when (ch) {
                '•' -> 0x95
                '–' -> 0x96
                '—' -> 0x97
                '°' -> 0xB0
                '±' -> 0xB1
                '×' -> 0xD7
                else -> if (ch.code in 32..126 || ch.code in 160..255) ch.code else '?'.code
            }
            hex.append(digits[(code ushr 4) and 0x0F])
            hex.append(digits[code and 0x0F])
        }
        return hex.toString()
    }

    fun generateManuals(
        docDir: File,
        totalVerifiedRuns: Int,
        fourCycleSummary: FourCycleSummary
    ): List<File> {
        val pages = listOf(
            renderPage1Overview(totalVerifiedRuns, fourCycleSummary),
            renderPage2MenuReference(),
            renderPage3StartingMap(),
            renderPage4StartingTable(),
            renderPage5PickupsAndRouting(),
            renderPage6ShootingAprilTagAndPark(),
            renderPage7FourCyclePlaybook(fourCycleSummary)
        )

        val pdfBytes = encodeVectorPdf(pages)
        val targets = listOf(
            File(docDir, "BioBuzz_Autonomous_Manual.pdf"),
            File(docDir, "BioBuzz_Autonomous_Manual_Comprehensive.pdf")
        )
        for (target in targets) {
            target.writeBytes(pdfBytes)
        }
        return targets
    }

    private fun newPageCanvas(pageNum: Int, totalPages: Int, title: String, subtitle: String): PdfCanvas {
        val g = PdfCanvas()
        g.fillRect(0, 0, PAGE_W, PAGE_H, C_BG)

        // Header bar
        g.fillRect(0, 0, PAGE_W, 132, C_NAVY)
        g.fillRect(0, 128, PAGE_W / 2, 6, C_BLUE)
        g.fillRect(PAGE_W / 2, 128, PAGE_W / 2, 6, C_RED)

        g.drawString(title, MARGIN, 58, fontSans(true, 34), C_WHITE)
        g.drawString(subtitle, MARGIN, 98, fontSans(false, 21), Rgb(148, 163, 184))

        val badgeText = "PAGE $pageNum OF $totalPages"
        val badgeFont = fontSans(true, 19)
        val bw = badgeFont.stringWidth(badgeText) + 34
        g.fillRoundRect(PAGE_W - MARGIN - bw, 36, bw, 44, 14, Rgb(51, 65, 85))
        g.drawString(badgeText, PAGE_W - MARGIN - bw + 17, 65, badgeFont, Rgb(226, 232, 240))

        // Footer
        g.drawLine(MARGIN, PAGE_H - 58, PAGE_W - MARGIN, PAGE_H - 58, C_BORDER, 1.5)
        val footFont = fontSans(false, 17)
        g.drawString("FTC BIOBUZZ • Universal Configurable Autonomous Operations Manual (17.5\"W × 17.0\"L + 3.0\" Scoop)", MARGIN, PAGE_H - 28, footFont, C_MUTED)
        val rightFoot = "Pinpoint Odometry • Pedro Pathing • Limelight 3A"
        g.drawString(rightFoot, PAGE_W - MARGIN - footFont.stringWidth(rightFoot), PAGE_H - 28, footFont, C_MUTED)
        return g
    }

    private fun drawCard(g: PdfCanvas, x: Int, y: Int, w: Int, h: Int, accent: Rgb? = null, bg: Rgb = C_WHITE) {
        g.fillRoundRect(x + 3, y + 4, w, h, 16, C_NAVY.withAlpha(18))
        g.fillRoundRect(x, y, w, h, 16, bg)
        g.strokeRoundRect(x, y, w, h, 16, C_BORDER, 1.8)
        if (accent != null) {
            g.fillRoundRect(x, y, 10, h, 8, accent)
            g.fillRect(x + 5, y, 5, h, accent)
        }
    }

    private fun drawPill(g: PdfCanvas, text: String, x: Int, y: Int, bg: Rgb, fg: Rgb, fontSize: Int = 18): Int {
        val font = fontSans(true, fontSize)
        val pw = font.stringWidth(text) + 24
        val ph = font.height + 10
        g.fillRoundRect(x, y, pw, ph, 10, bg)
        g.drawString(text, x + 12, y + font.ascent + 4, font, fg)
        return pw
    }

    private fun drawWrappedText(
        g: PdfCanvas,
        text: String,
        x: Int,
        startY: Int,
        maxWidth: Int,
        lineHeight: Int,
        font: FontSpec,
        color: Rgb
    ): Int {
        var y = startY
        for (paragraph in text.split("\n")) {
            val words = paragraph.split(" ")
            var line = StringBuilder()
            for (word in words) {
                val candidate = if (line.isEmpty()) word else "$line $word"
                if (font.stringWidth(candidate) <= maxWidth) {
                    line = StringBuilder(candidate)
                } else {
                    if (line.isNotEmpty()) {
                        g.drawString(line.toString(), x, y, font, color)
                        y += lineHeight
                    }
                    line = StringBuilder(word)
                }
            }
            if (line.isNotEmpty()) {
                g.drawString(line.toString(), x, y, font, color)
                y += lineHeight
            }
        }
        return y
    }

    private fun fitText(font: FontSpec, text: String, maxUnits: Int): String {
        if (font.stringWidth(text) <= maxUnits) return text
        var s = text
        while (s.length > 3 && font.stringWidth("$s...") > maxUnits) {
            s = s.dropLast(1)
        }
        return "$s..."
    }

    private fun drawTable(
        g: PdfCanvas,
        x: Int,
        y: Int,
        colWidths: IntArray,
        headers: List<String>,
        rows: List<List<String>>,
        rowHeight: Int = 42,
        headerBg: Rgb = C_NAVY,
        bodyFontSize: Int = 17,
        monoCols: Set<Int> = emptySet(),
        rowTint: ((Int, List<String>) -> Rgb?)? = null
    ): Int {
        val totalW = colWidths.sum()
        val headerH = rowHeight + 4
        g.fillRoundRect(x, y, totalW, headerH, 12, headerBg)
        g.fillRect(x, y + headerH - 8, totalW, 8, headerBg)

        val hFont = fontSans(true, bodyFontSize + 1)
        var cx = x
        for (c in headers.indices) {
            g.drawString(headers[c], cx + 12, y + (headerH + hFont.ascent - hFont.descent) / 2, hFont, C_WHITE)
            cx += colWidths[c]
        }

        var ry = y + headerH
        for ((rIdx, row) in rows.withIndex()) {
            val bg = rowTint?.invoke(rIdx, row) ?: if (rIdx % 2 == 0) C_WHITE else Rgb(241, 245, 249)
            g.fillRect(x, ry, totalW, rowHeight, bg)
            g.drawLine(x, ry + rowHeight, x + totalW, ry + rowHeight, Rgb(226, 232, 240), 1.0)

            cx = x
            for (c in row.indices) {
                if (c > 0) {
                    g.drawLine(cx, ry, cx, ry + rowHeight, Rgb(226, 232, 240), 1.0)
                }
                val cellFont = if (c in monoCols) {
                    fontMono(true, bodyFontSize - 1)
                } else {
                    fontSans(c == 0, bodyFontSize)
                }
                val cellText = fitText(cellFont, row[c], colWidths[c] - 20)
                val ty = ry + (rowHeight + cellFont.ascent - cellFont.descent) / 2
                g.drawString(cellText, cx + 10, ty, cellFont, C_NAVY)
                cx += colWidths[c]
            }
            ry += rowHeight
        }
        g.strokeRoundRect(x, y, totalW, ry - y, 12, C_BORDER, 1.6)
        return ry
    }

    private fun drawFieldBase(
        g: PdfCanvas,
        boxX: Int,
        boxY: Int,
        boxSize: Int,
        showTileNumbers: Boolean = true,
        showHighways: Boolean = false,
        overlay: (fx: (Double) -> Double, fy: (Double) -> Double) -> Unit
    ) {
        val pad = 36.0
        val inner = boxSize - 2.0 * pad
        val scale = inner / 144.0
        val fx: (Double) -> Double = { xIn -> boxX + pad + xIn * scale }
        val fy: (Double) -> Double = { yIn -> boxY + pad + (144.0 - yIn) * scale }

        g.fillRoundRect(boxX, boxY, boxSize, boxSize, 16, Rgb(30, 41, 59))

        // 6x6 foam tiles (24" x 24")
        val tileFont = fontSans(true, 14)
        for (row in 0 until 6) {
            for (col in 0 until 6) {
                val x0 = fx(col * 24.0)
                val yTop = fy((row + 1) * 24.0)
                val w = fx((col + 1) * 24.0) - x0
                val h = fy(row * 24.0) - yTop
                val tileFill = if ((row + col) % 2 == 0) Rgb(226, 232, 240) else Rgb(214, 222, 232)
                g.fillRect(x0, yTop, w, h, tileFill)
                g.strokeRect(x0, yTop, w, h, Rgb(148, 163, 184), 1.1)
                if (showTileNumbers) {
                    val tileNum = row * 6 + col + 1
                    g.drawString("T$tileNum", x0 + 6, yTop + 17, tileFont, Rgb(100, 116, 139))
                }
            }
        }

        // Axis ticks & wall banners
        val axisFont = fontMono(true, 13)
        for (mark in listOf(0, 24, 48, 72, 96, 120, 144)) {
            val sx = "$mark\""
            g.drawString(sx, fx(mark.toDouble()) - axisFont.stringWidth(sx) / 2.0, boxY + boxSize - 9, axisFont, Rgb(226, 232, 240))
            g.drawString(sx, boxX + 4, fy(mark.toDouble()) + 5, axisFont, Rgb(226, 232, 240))
        }
        val wallFont = fontSans(true, 15)
        val audLbl = "AUDIENCE WALL (Y = 0\")"
        g.drawString(audLbl, boxX + (boxSize - wallFont.stringWidth(audLbl)) / 2, boxY + boxSize - 22, wallFont, Rgb(251, 191, 36))
        val farLbl = "FAR SIDE WALL (Y = 144\")"
        g.drawString(farLbl, boxX + (boxSize - wallFont.stringWidth(farLbl)) / 2, boxY + 23, wallFont, Rgb(251, 191, 36))

        // Gardens: Red (0..24, 0..24) & Blue (120..144, 120..144) — each holds 4x Yellow Pollen
        g.fillRect(fx(0.0), fy(24.0), fx(24.0) - fx(0.0), fy(0.0) - fy(24.0), C_RED.withAlpha(55))
        g.strokeRect(fx(0.0), fy(24.0), fx(24.0) - fx(0.0), fy(0.0) - fy(24.0), C_RED, 2.2)
        for (bx in listOf(3.0, 7.5, 12.0, 16.5)) {
            g.fillCircle(fx(bx), fy(2.5), 5.0, Rgb(250, 204, 21))
        }

        g.fillRect(fx(120.0), fy(144.0), fx(144.0) - fx(120.0), fy(120.0) - fy(144.0), C_BLUE.withAlpha(55))
        g.strokeRect(fx(120.0), fy(144.0), fx(144.0) - fx(120.0), fy(120.0) - fy(144.0), C_BLUE, 2.2)
        for (bx in listOf(127.5, 132.0, 136.5, 141.0)) {
            g.fillCircle(fx(bx), fy(141.5), 5.0, Rgb(250, 204, 21))
        }

        // Half-Tile Park Zones: Red [0..12, 96..120], Blue [132..144, 24..48]
        val rp = BioBuzzFieldGeometry.RED_PARK_ZONE
        g.fillRect(fx(rp.minX), fy(rp.maxY), fx(rp.maxX) - fx(rp.minX), fy(rp.minY) - fy(rp.maxY), C_RED.withAlpha(85))
        g.strokeRect(fx(rp.minX), fy(rp.maxY), fx(rp.maxX) - fx(rp.minX), fy(rp.minY) - fy(rp.maxY), C_RED, 2.4)
        g.drawLine(fx(rp.minX), fy(rp.midY), fx(rp.maxX), fy(rp.midY), C_RED, 1.4, 5.0 to 4.0)

        val bp = BioBuzzFieldGeometry.BLUE_PARK_ZONE
        g.fillRect(fx(bp.minX), fy(bp.maxY), fx(bp.maxX) - fx(bp.minX), fy(bp.minY) - fy(bp.maxY), C_BLUE.withAlpha(85))
        g.strokeRect(fx(bp.minX), fy(bp.maxY), fx(bp.maxX) - fx(bp.minX), fy(bp.minY) - fy(bp.maxY), C_BLUE, 2.4)
        g.drawLine(fx(bp.minX), fy(bp.midY), fx(bp.maxX), fy(bp.midY), C_BLUE, 1.4, 5.0 to 4.0)

        if (showHighways) {
            for (hx in listOf(26.5, 72.0, 117.5)) {
                g.drawLine(fx(hx), fy(12.0), fx(hx), fy(132.0), C_TEAL.withAlpha(190), 2.4, 9.0 to 7.0)
            }
            for (hy in listOf(26.5, 117.5)) {
                g.drawLine(fx(12.0), fy(hy), fx(132.0), fy(hy), C_PURPLE.withAlpha(190), 2.4, 9.0 to 7.0)
            }
        }

        // Center Hive & Rigid Support Legs
        g.fillRect(fx(48.0), fy(96.0), fx(96.0) - fx(48.0), fy(48.0) - fy(96.0), Rgb(245, 158, 11, 55))
        g.strokeRect(fx(48.0), fy(96.0), fx(96.0) - fx(48.0), fy(48.0) - fy(96.0), Rgb(180, 83, 9), 2.0)
        val hiveFont = fontSans(true, 16)
        val hiveTxt = "CENTER HIVE"
        g.drawString(hiveTxt, fx(72.0) - hiveFont.stringWidth(hiveTxt) / 2.0, fy(72.0) + 6, hiveFont, Rgb(146, 64, 14))

        for (leg in BioBuzzFieldGeometry.HIVE_LEGS) {
            val lw = (fx(leg.maxX) - fx(leg.minX)).coerceAtLeast(6.0)
            g.fillRect(fx(leg.minX), fy(leg.maxY), lw, fy(leg.minY) - fy(leg.maxY), C_NAVY)
        }

        // 4 Perimeter Flowers
        for (fl in BioBuzzFieldGeometry.FLOWERS) {
            val isRedFl = fl.flowerTarget == PickupTarget.RED_PARK_SIDE || fl.flowerTarget == PickupTarget.RED_GARDEN_SIDE
            val rx = fx(fl.minX)
            val ry = fy(fl.maxY)
            val rw = (fx(fl.maxX) - fx(fl.minX)).coerceAtLeast(10.0)
            val rh = (fy(fl.minY) - fy(fl.maxY)).coerceAtLeast(10.0)
            g.fillRect(rx, ry, rw, rh, Rgb(250, 204, 21))
            g.strokeRect(rx, ry, rw, rh, if (isRedFl) C_RED else C_BLUE, 2.4)
        }

        // Outer Field Perimeter Wall
        g.strokeRect(fx(0.0), fy(144.0), fx(144.0) - fx(0.0), fy(0.0) - fy(144.0), C_NAVY, 3.5)

        overlay(fx, fy)
    }

    private fun drawRobotFootprint(
        g: PdfCanvas,
        fx: (Double) -> Double,
        fy: (Double) -> Double,
        pose: Pose,
        fill: Rgb,
        stroke: Rgb,
        label: String? = null,
        scooperDown: Boolean = false
    ) {
        if (scooperDown) {
            val sc = BioBuzzFieldGeometry.getScooperCorners(pose.x(), pose.y(), pose.heading())
                .map { fx(it.x) to fy(it.y) }
            g.drawPolygon(sc, Rgb(250, 204, 21, 230), Rgb(161, 98, 7), 2.0)
        }

        val corners = BioBuzzFieldGeometry.getChassisCorners(pose.x(), pose.y(), pose.heading())
            .map { fx(it.x) to fy(it.y) }
        g.drawPolygon(corners, fill, stroke, 2.4)

        val cx = fx(pose.x())
        val cy = fy(pose.y())
        val nx = fx(pose.x() + 8.5 * cos(pose.heading()))
        val ny = fy(pose.y() + 8.5 * sin(pose.heading()))
        g.drawLine(cx, cy, nx, ny, C_WHITE, 3.0)
        g.fillCircle(nx, ny, 4.0, C_WHITE)

        if (label != null) {
            val lf = fontSans(true, 14)
            val lw = lf.stringWidth(label) + 10
            g.fillRoundRect(cx - lw / 2.0, cy - 11.0, lw, 21, 6, C_NAVY.withAlpha(225))
            g.drawString(label, cx - lw / 2.0 + 5.0, cy + 4.0, lf, C_WHITE)
        }
    }

    // =========================================================================================
    // PAGE 1: OVERVIEW, OPMODES, TIMELINE & PRE-MATCH CHECKLIST
    // =========================================================================================
    private fun renderPage1Overview(totalVerifiedRuns: Int, fourCycle: FourCycleSummary): PdfCanvas {
        val g = newPageCanvas(
            1, 7,
            "BIOBUZZ UNIVERSAL AUTONOMOUS MANUAL",
            "OpMode Selection • Auto-to-TeleOp Transition • 4-Cycle (16-Pollen) Architecture • Pit Checklist"
        )
        var y = 160
        val fullW = PAGE_W - 2 * MARGIN

        drawCard(g, MARGIN, y, fullW, 180, accent = C_GREEN, bg = Rgb(240, 253, 244))
        g.drawString("Competition-Ready 1 to 4 Cycle Autonomous (16 Total Pollen + Guaranteed Half-Tile Park)", MARGIN + 28, y + 40, fontSans(true, 25), C_NAVY)
        val c4ShotDoneSec = fourCycle.redSweep.activityTimeline
            .lastOrNull { it.activity == AutoActivityKind.AIM_AND_SHOOT }?.endSec ?: 25.91
        drawWrappedText(
            g,
            "Every alliance has 4 autonomous scoring loads on the field: C1 Preload (4x Yellow Pollen) + Alliance Garden (4x Yellow Pollen) + " +
                "Alliance Flower A (4x Yellow Pollen) + Alliance Flower B (4x Yellow Pollen) = 16 Yellow Pollen. With flywheel pre-spin and fast " +
                "+3.0\" wall-seated scooping, our 4-cycle sweep finishes all 4 shots at ${String.format(Locale.US, "%.2fs", c4ShotDoneSec)} " +
                "(ahead of the unchanged <= 26.50s park cutoff!) and settles parked at ${String.format(Locale.US, "%.2fs", fourCycle.redSweep.completionTimeSec)}. " +
                "Closed-loop physics verified across $totalVerifiedRuns trajectories with 0 collisions and 100% timely parking.",
            MARGIN + 28, y + 74, fullW - 52, 27, fontSans(false, 18), C_SLATE
        )
        y += 202

        g.drawString("1. Selecting the Autonomous OpMode on the Driver Station", MARGIN, y + 24, fontSans(true, 24), C_NAVY)
        y += 38

        y = drawTable(
            g = g,
            x = MARGIN,
            y = y,
            colWidths = intArrayOf(410, 175, 415, 394),
            headers = listOf("Autonomous OpMode Name", "Alliance", "Auto-Queued TeleOp OpMode", "When to Use"),
            rows = listOf(
                listOf("Universal Auto - RED ALLIANCE", "RED (Locked)", "BioBuzz Teleop - RED ALLIANCE", "PRIMARY for all Red Alliance matches"),
                listOf("Universal Auto - BLUE ALLIANCE", "BLUE (Locked)", "BioBuzz Teleop - BLUE ALLIANCE", "PRIMARY for all Blue Alliance matches"),
                listOf("Universal Configurable Auto", "RED / BLUE", "Dynamic (matches saved Alliance)", "Practice / testing both alliances")
            ),
            rowHeight = 52,
            bodyFontSize = 17,
            monoCols = setOf(0, 2),
            rowTint = { idx, _ ->
                when (idx) {
                    0 -> Rgb(254, 242, 242)
                    1 -> Rgb(239, 246, 255)
                    else -> C_WHITE
                }
            }
        )
        y += 26

        val colW = (fullW - 26) / 2
        val boxH = 434
        drawCard(g, MARGIN, y, colW, boxH, accent = C_BLUE)
        g.drawString("Automatic Alliance TeleOp Hand-Off", MARGIN + 26, y + 38, fontSans(true, 22), C_NAVY)
        val teleopBullets = listOf(
            "• Selecting Universal Auto - RED or BLUE immediately queues the matching Alliance TeleOp on the Driver Station.",
            "• In Universal Configurable Auto, changing Alliance in INIT updates OpModeMeta.autoTransition live via AutoTeleOpPreselector.",
            "• Keep the Driver Station 30s Auto Timer ON for official matches. Even if turned OFF in practice, the OpMode self-stops at 30.05s so TeleOp still queues cleanly.",
            "• Flower pickup targets in C2, C3, and C4 are automatically restricted to your selected alliance's flowers!"
        )
        var ty = y + 74
        for (b in teleopBullets) {
            ty = drawWrappedText(g, b, MARGIN + 26, ty, colW - 44, 26, fontSans(false, 17), C_SLATE) + 10
        }

        val rx = MARGIN + colW + 26
        drawCard(g, rx, y, colW, boxH, accent = C_AMBER)
        g.drawString("30.0s Autonomous Execution Architecture", rx + 26, y + 38, fontSans(true, 22), C_NAVY)
        val phases = listOf(
            "0.0s – Delay" to "Optional 0–15s partner clearance delay (flywheels idle, brakes engaged).",
            "Cycle 1 (Preload)" to "Pre-spins flywheels while pulling straight off wall; checks upright AprilTag & fires 4x Yellow Pollen preloads.",
            "Cycles 2, 3 & 4" to "Each active cycle collects Garden (4x Yellow Pollen) or Flower (4x Yellow Pollen), pre-spins on return, & shoots.",
            "<= 26.5s Park Cutoff" to "Unchanged dynamic cutoff min(26.5s, 30.0s - reserve) preempts late cycles & parks safely before 30.0s!"
        )
        var py = y + 74
        for ((tag, desc) in phases) {
            drawPill(g, tag, rx + 26, py - 18, C_AMBER_SOFT, Rgb(146, 64, 14), 16)
            py = drawWrappedText(g, desc, rx + 26, py + 26, colW - 44, 24, fontSans(false, 17), C_SLATE) + 18
        }
        y += boxH + 26

        drawCard(g, MARGIN, y, fullW, PAGE_H - 78 - y, accent = C_NAVY)
        g.drawString("2. Mandatory 7-Step Pre-Match Field Setup Checklist", MARGIN + 28, y + 40, fontSans(true, 24), C_NAVY)

        val steps = listOf(
            "1. Battery & Pods: Verify fresh >= 13.0V battery; GoBILDA Pinpoint dead-wheel pods clean and sprung firmly on tiles.",
            "2. Preload Pollen: Load all 4 Yellow Pollen preloads; confirm front scooper is physically UP.",
            "3. Select Alliance OpMode: Choose Universal Auto - RED ALLIANCE or Universal Auto - BLUE ALLIANCE on the Driver Station.",
            "4. Press INIT & Configure Menu: Use Gamepad 1 D-Pad Up/Down & Left/Right to set Start Side, C1–C4, and Park Half (auto-saved).",
            "5. Align Robot Physically to Exact Seam: Place rear bumper FLUSH against starting wall (Y=0\" or Y=144\") and side bumper on the exact tile seam shown in Start Position: telemetry (Pages 3–4). Pinpoint zeroes continuously throughout INIT!",
            "6. Verify Telemetry Readouts: Confirm Auto-Preselecting: shows your alliance TeleOp and Limelight: reports an upright tag (if facing an open cell).",
            "7. Hands Off & Press PLAY: Confirm Driver Station 30s Autonomous Timer toggle is ON. Robot executes C1–C4 + Half-Tile Park automatically."
        )
        var cy = y + 78
        for (step in steps) {
            cy = drawWrappedText(g, step, MARGIN + 30, cy, fullW - 56, 26, fontSans(false, 17), C_SLATE) + 10
        }
        return g
    }

    // =========================================================================================
    // PAGE 2: COMPLETE DRIVER HUB MENU REFERENCE & TELEMETRY GUIDE
    // =========================================================================================
    private fun renderPage2MenuReference(): PdfCanvas {
        val g = newPageCanvas(
            2, 7,
            "DRIVER HUB MENU & CONFIGURATION GUIDE",
            "Gamepad 1 Controls • Progressive 11 / 15 / 19-Item Menu (C1–C4) • Telemetry & JSON Import"
        )
        var y = 158
        val fullW = PAGE_W - 2 * MARGIN

        drawCard(g, MARGIN, y, fullW, 108, accent = C_PURPLE, bg = Rgb(245, 243, 255))
        g.drawString("Gamepad 1 Controls During INIT (All Changes Auto-Save to Control Hub Flash Immediately)", MARGIN + 26, y + 36, fontSans(true, 21), C_NAVY)
        var kx = MARGIN + 26
        val kFont = fontSans(false, 18)
        kx += drawPill(g, "D-Pad UP / DOWN", kx, y + 52, C_NAVY, C_WHITE, 17) + 12
        g.drawString("Move > Cursor <", kx, y + 76, kFont, C_SLATE); kx += 175
        kx += drawPill(g, "D-Pad LEFT / RIGHT", kx, y + 52, C_BLUE, C_WHITE, 17) + 12
        g.drawString("Cycle Option & Save", kx, y + 76, kFont, C_SLATE); kx += 195
        kx += drawPill(g, "B = RED  /  X = BLUE", kx, y + 52, C_RED, C_WHITE, 17) + 12
        g.drawString("(Unlocked OpMode only)", kx, y + 76, kFont, C_SLATE)
        y += 126

        g.drawString("Complete Driver Hub Menu Items (Progressive Visibility: C3 unlocks when C2 != NONE; C4 unlocks when C3 != NONE)", MARGIN, y + 20, fontSans(true, 21), C_NAVY)
        y += 32

        val menuRows = listOf(
            listOf("0", "Alliance", "RED, BLUE (or LOCKED)", "Sets alliance, TeleOp transition & allowed alliance flowers"),
            listOf("1", "Start Side", "AUDIENCE, FAR_SIDE", "Starting wall: Audience (Y=8.5\", 90°) or Far Side (Y=135.5\", 270°)"),
            listOf("2", "C1 Start Delay", "0s .. 15s (1s steps)", "Wait on wall before C1 move to clear an alliance partner's path"),
            listOf("3", "C1 Shoot Pos", "ANGLED, STRAIGHT", "Selects both your physical starting tile AND C1 preload shot pose"),
            listOf("4", "C2 Target", "GARDEN, 2x Alliance Flowers, NONE", "Balls to collect in Cycle 2 (NONE hides C3 & C4 -> 11-item menu)"),
            listOf("5", "C2 Route", "CORRIDOR, CENTER", "Highway used for C2 (CORRIDOR = X=26.5/117.5; CENTER = X=72.0)"),
            listOf("6", "C2 Side", "AUDIENCE, FAR_SIDE", "Field side to return & shoot collected C2 balls"),
            listOf("7", "C2 Shoot Pos", "STRAIGHT, ANGLED", "Shooting pocket geometry on C2 return side"),
            listOf("8*", "C3 Target", "NONE, GARDEN, 2x Alliance Flowers", "Cycle 3 pickup (NONE hides C4 -> 15-item menu; active -> 19 items)"),
            listOf("9*", "C3 Route", "CENTER, CORRIDOR", "Highway used for Cycle 3 pickup & return"),
            listOf("10*", "C3 Side", "AUDIENCE, FAR_SIDE", "Field side to return & shoot collected C3 balls"),
            listOf("11*", "C3 Shoot Pos", "STRAIGHT, ANGLED", "Shooting pocket geometry on C3 return side"),
            listOf("12**", "C4 Target", "NONE, GARDEN, 2x Alliance Flowers", "4th scoring cycle! Shown automatically when C2 & C3 != NONE"),
            listOf("13**", "C4 Route", "CORRIDOR, CENTER", "Highway used for Cycle 4 pickup & return"),
            listOf("14**", "C4 Side", "FAR_SIDE, AUDIENCE", "Field side to return & shoot collected C4 balls"),
            listOf("15**", "C4 Shoot Pos", "ANGLED, STRAIGHT", "Shooting pocket geometry on C4 return side"),
            listOf("Last-2", "Strict AprilTag", "ON, OFF", "ON = verifies upright Hive cell tag; auto-reroutes to opposite side!"),
            listOf("Last-1", "End Game Park", "BOTTOM_HALF, TOP_HALF, NONE", "Selects outer corner of 12\"×24\" park away from partner robot"),
            listOf("Last", "End Game Route", "CORRIDOR, CENTER", "Transit lane into X=33\"/111\" partner-bypass park approach")
        )
        y = drawTable(
            g = g,
            x = MARGIN,
            y = y,
            colWidths = intArrayOf(92, 225, 395, 682),
            headers = listOf("Idx", "Menu Label", "Available Values", "Function & Match Guidance"),
            rows = menuRows,
            rowHeight = 40,
            bodyFontSize = 15,
            monoCols = setOf(0, 1, 2),
            rowTint = { idx, _ ->
                when (idx) {
                    in 4..7 -> Rgb(240, 249, 255)
                    in 8..11 -> Rgb(245, 243, 255)
                    in 12..15 -> Rgb(236, 253, 245)
                    else -> null
                }
            }
        )
        y += 24

        val bottomH = PAGE_H - 76 - y
        val leftW = 665
        val rightW = fullW - leftW - 24

        drawCard(g, MARGIN, y, leftW, bottomH, bg = C_NAVY)
        g.drawString("DRIVER STATION TELEMETRY PREVIEW (INIT)", MARGIN + 22, y + 32, fontMono(true, 17), Rgb(56, 189, 248))
        val dsLines = listOf(
            "=== CYCLE AUTO CONFIGURATION ===" to Rgb(248, 250, 252),
            "D-Pad Up/Down to Select, L/R to Change" to Rgb(148, 163, 184),
            "   Alliance: RED (LOCKED)" to Rgb(248, 113, 113),
            "   Start Side: AUDIENCE" to Rgb(226, 232, 240),
            "   C1 Start Delay: 0s" to Rgb(226, 232, 240),
            "   C1 Shoot Pos: ANGLED" to Rgb(226, 232, 240),
            "   C2 Target: GARDEN  |  C3: RED_GARDEN_SIDE" to Rgb(196, 181, 253),
            " > C4 Target: RED_PARK_SIDE <" to Rgb(74, 222, 128),
            "   Strict AprilTag: ON  |  Park: TOP_HALF" to Rgb(226, 232, 240),
            "--------------------------------" to Rgb(100, 116, 139),
            "Auto-Preselecting: BioBuzz Teleop - RED ALLIANCE" to Rgb(250, 204, 21),
            "Start Position: Tile 2, X=24\" Seam (32.75, 8.5, 90°)" to Rgb(56, 189, 248),
            "Limelight: Tag #31 | Dist: 62.5\"" to Rgb(74, 222, 128)
        )
        var dy = y + 60
        val dsFont = fontMono(true, 15)
        for ((txt, col) in dsLines) {
            g.drawString(txt, MARGIN + 22, dy, dsFont, col)
            dy += 25
        }

        val rx = MARGIN + leftW + 24
        drawCard(g, rx, y, rightW, bottomH, accent = C_TEAL)
        g.drawString("Alliance Flower Lock & JSON Config Import", rx + 24, y + 36, fontSans(true, 21), C_NAVY)
        val notes = listOf(
            "• Alliance-Only Flower Filtering: RED only cycles NONE -> GARDEN -> RED_PARK_SIDE (Flower 1 Top) -> RED_GARDEN_SIDE (Flower 4 Left). BLUE only cycles NONE -> GARDEN -> BLUE_GARDEN_SIDE (Flower 2 Right) -> BLUE_PARK_SIDE (Flower 3 Bottom).",
            "• Symmetric Auto-Remap: Switching RED <-> BLUE automatically maps GARDEN_SIDE <-> GARDEN_SIDE and PARK_SIDE <-> PARK_SIDE across C2, C3, and C4 so you never accidentally scoop an opponent flower.",
            "• Web Inspector One-Click Config: Design & simulate any 1–4 cycle route in doc/auto_inspector.html, click Export auto_config.json, and push to /sdcard/FIRST/auto_config.json — AutoConfigManager imports it into SharedPreferences on next INIT."
        )
        var ny = y + 70
        for (n in notes) {
            ny = drawWrappedText(g, n, rx + 24, ny, rightW - 42, 24, fontSans(false, 16), C_SLATE) + 10
        }
        return g
    }

    // =========================================================================================
    // PAGE 3: ALL 8 PHYSICAL STARTING POSITIONS — HIGH-RES 144"x144" DIAGRAM
    // =========================================================================================
    private fun renderPage3StartingMap(): PdfCanvas {
        val g = newPageCanvas(
            3, 7,
            "ALL 8 STARTING POSITIONS — FIELD MAP",
            "Exact 17.5\"W × 17.0\"L Footprints • Rear Bumper Flush Against Starting Wall • Orthogonal Start Heading"
        )
        val fullW = PAGE_W - 2 * MARGIN
        val mapSize = 1220
        val mapX = (PAGE_W - mapSize) / 2
        val mapY = 156

        drawFieldBase(g, mapX, mapY, mapSize, showTileNumbers = true, showHighways = false) { fx, fy ->
            for ((seamX, col) in listOf(24.0 to C_RED, 48.0 to C_RED, 72.0 to C_PURPLE, 96.0 to C_BLUE, 120.0 to C_BLUE)) {
                g.drawLine(fx(seamX), fy(0.0), fx(seamX), fy(26.0), col.withAlpha(155), 2.4, 7.0 to 5.0)
                g.drawLine(fx(seamX), fy(118.0), fx(seamX), fy(144.0), col.withAlpha(155), 2.4, 7.0 to 5.0)
            }

            data class StartSpec(val code: String, val alliance: AllianceColor, val side: StartSide, val shoot: ShootPos)
            val specs = listOf(
                StartSpec("R1", AllianceColor.RED, StartSide.AUDIENCE, ShootPos.ANGLED),
                StartSpec("R2", AllianceColor.RED, StartSide.AUDIENCE, ShootPos.STRAIGHT),
                StartSpec("R3", AllianceColor.RED, StartSide.FAR_SIDE, ShootPos.ANGLED),
                StartSpec("R4", AllianceColor.RED, StartSide.FAR_SIDE, ShootPos.STRAIGHT),
                StartSpec("B1", AllianceColor.BLUE, StartSide.AUDIENCE, ShootPos.STRAIGHT),
                StartSpec("B2", AllianceColor.BLUE, StartSide.AUDIENCE, ShootPos.ANGLED),
                StartSpec("B3", AllianceColor.BLUE, StartSide.FAR_SIDE, ShootPos.STRAIGHT),
                StartSpec("B4", AllianceColor.BLUE, StartSide.FAR_SIDE, ShootPos.ANGLED)
            )

            val badgeFont = fontMono(true, 13)
            for (sp in specs) {
                val p = AutoRoutePlanner.getStartPose(sp.alliance, sp.side, sp.shoot)
                val c1 = AutoRoutePlanner.getShootPose(sp.alliance, sp.shoot, sp.side)
                val isRed = sp.alliance == AllianceColor.RED
                val baseCol = if (isRed) C_RED else C_BLUE
                val darkStroke = if (isRed) Rgb(127, 29, 29) else Rgb(30, 58, 138)

                g.drawLine(fx(p.x()), fy(p.y()), fx(c1.x()), fy(c1.y()), baseCol.withAlpha(165), 3.0, 6.0 to 5.0)
                drawRobotFootprint(g, fx, fy, c1, baseCol.withAlpha(50), baseCol.withAlpha(125))
                drawRobotFootprint(g, fx, fy, p, baseCol.withAlpha(220), darkStroke, label = sp.code)

                val coordTxt = String.format(Locale.US, "%s (%.2f, %.1f)", sp.code, p.x(), p.y())
                    .replace(".00,", ".0,")
                val cw = badgeFont.stringWidth(coordTxt) + 12
                val cyOff = if (sp.side == StartSide.AUDIENCE) fy(32.5) else fy(111.5)
                g.fillRoundRect(fx(p.x()) - cw / 2.0, cyOff - 12.0, cw, 20, 6, C_WHITE.withAlpha(240))
                g.strokeRoundRect(fx(p.x()) - cw / 2.0, cyOff - 12.0, cw, 20, 6, baseCol, 1.4)
                g.drawString(coordTxt, fx(p.x()) - cw / 2.0 + 6.0, cyOff + 3.0, badgeFont, baseCol)
            }
        }

        val cardY = mapY + mapSize + 20
        val cardH = PAGE_H - 74 - cardY
        drawCard(g, MARGIN, cardY, fullW, cardH, accent = C_NAVY)
        g.drawString("Universal Starting Wall Rules (Applies to ALL 8 Start Positions R1–R4 & B1–B4)", MARGIN + 26, cardY + 38, fontSans(true, 22), C_NAVY)

        val rules = listOf(
            "1. ALWAYS Flush & Square on the Perimeter Wall: Audience starts (R1, R2, B1, B2) sit at Y = 8.50\" (rear bumper flush on Y = 0\" wall) facing 90° North. Far Side starts (R3, R4, B3, B4) sit at Y = 135.50\" (rear bumper flush on Y = 144\" wall) facing 270° South.",
            "2. NEVER Pre-Angle the Robot on the Wall: Even when C1 Shoot Pos = ANGLED, place the robot SQUARE (90° or 270°) against the wall! planStartToFirstShoot pulls straight forward to Y = 24.0\" / 120.0\" FIRST before turning to 55.5° / 304.5° / 124.5° / 235.5° so rear corners never clip the wall.",
            "3. Zero-Guesswork Seam Alignment: 6 of 8 starts align a side bumper directly FLUSH on a tile seam — R1/R3 on X = 24.0\", B2/B4 on X = 120.0\", R4 on the right seam of Tile 33 (X = 72.0\"), and B1 on the left seam of Tile 4 (X = 72.0\")!"
        )
        var ry = cardY + 74
        for (r in rules) {
            ry = drawWrappedText(g, r, MARGIN + 26, ry, fullW - 48, 25, fontSans(false, 17), C_SLATE) + 10
        }
        return g
    }

    // =========================================================================================
    // PAGE 4: STARTING POSITIONS PHYSICAL ALIGNMENT TABLE & PINPOINT CALIBRATION
    // =========================================================================================
    private fun renderPage4StartingTable(): PdfCanvas {
        val g = newPageCanvas(
            4, 7,
            "STARTING POSITIONS — EXACT BUMPER & SEAM TABLE",
            "Pit & Field Setup Reference for All 8 Starts (17.5\" Wide = ±8.75\" X, 17.0\" Long = ±8.50\" Y)"
        )
        var y = 160
        val fullW = PAGE_W - 2 * MARGIN

        g.drawString("Complete Starting Pose & Physical Tile-Seam Alignment Table", MARGIN, y + 22, fontSans(true, 23), C_NAVY)
        y += 36

        val rows = listOf(
            listOf("R1", "RED • AUDIENCE • ANGLED", "Tile 2", "(32.75\", 8.50\", 90°)", "[24.00\" .. 41.50\"]", "Rear on Y=0\"; West (left) bumper FLUSH on X=24\" seam"),
            listOf("R2", "RED • AUDIENCE • STRAIGHT", "Tile 3", "(57.00\", 8.50\", 90°)", "[48.25\" .. 65.75\"]", "Rear on Y=0\"; West (left) bumper 0.25\" East of X=48\" seam"),
            listOf("R3", "RED • FAR_SIDE • ANGLED", "Tile 32", "(32.75\", 135.50\", 270°)", "[24.00\" .. 41.50\"]", "Rear on Y=144\"; West (robot-right) bumper FLUSH on X=24\" seam"),
            listOf("R4", "RED • FAR_SIDE • STRAIGHT", "Tile 33", "(63.25\", 135.50\", 270°)", "[54.50\" .. 72.00\"]", "Rear on Y=144\"; East (right of T33) bumper FLUSH on X=72\" seam"),
            listOf("B1", "BLUE • AUDIENCE • STRAIGHT", "Tile 4", "(80.75\", 8.50\", 90°)", "[72.00\" .. 89.50\"]", "Rear on Y=0\"; West (left of T4) bumper FLUSH on X=72\" seam"),
            listOf("B2", "BLUE • AUDIENCE • ANGLED", "Tile 5", "(111.25\", 8.50\", 90°)", "[102.50\" .. 120.00\"]", "Rear on Y=0\"; East (right) bumper FLUSH on X=120\" seam"),
            listOf("B3", "BLUE • FAR_SIDE • STRAIGHT", "Tile 34", "(87.00\", 135.50\", 270°)", "[78.25\" .. 95.75\"]", "Rear on Y=144\"; East (robot-left) bumper 0.25\" West of X=96\" seam"),
            listOf("B4", "BLUE • FAR_SIDE • ANGLED", "Tile 35", "(111.25\", 135.50\", 270°)", "[102.50\" .. 120.00\"]", "Rear on Y=144\"; East (robot-left) bumper FLUSH on X=120\" seam")
        )

        y = drawTable(
            g = g,
            x = MARGIN,
            y = y,
            colWidths = intArrayOf(68, 285, 98, 228, 195, 520),
            headers = listOf("ID", "Menu Selection", "Tile", "Center Pose", "Chassis X Span", "Physical Wall & Tile-Seam Alignment Rule"),
            rows = rows,
            rowHeight = 58,
            bodyFontSize = 15,
            monoCols = setOf(0, 3, 4),
            rowTint = { idx, _ -> if (idx < 4) Rgb(254, 242, 242) else Rgb(239, 246, 255) }
        )
        y += 30

        val diagH = 385
        drawCard(g, MARGIN, y, fullW, diagH, accent = C_BLUE)
        g.drawString("How to Sight the 4 Most Common Starting Alignments in 5 Seconds", MARGIN + 26, y + 38, fontSans(true, 22), C_NAVY)

        val miniW = (fullW - 76) / 2
        val miniH = 140
        val guides = listOf(
            Triple("R1 / R3 — RED ANGLED (Tile 2 or Tile 32)", "Press rear bumper flat on wall. Slide West side of robot until FLUSH with the Tile 1|2 (or 31|32) seam at X = 24.0\". Keeps Tile 1 Red Garden completely open!", C_RED),
            Triple("B2 / B4 — BLUE ANGLED (Tile 5 or Tile 35)", "Press rear bumper flat on wall. Slide East side of robot until FLUSH with the Tile 5|6 (or 35|36) seam at X = 120.0\". Keeps Tile 36 Blue Garden completely open!", C_BLUE),
            Triple("R2 / B3 — OUTER STRAIGHT (Tile 3 or Tile 34)", "R2: Rear on Y=0\", West bumper just 1/4\" inside Tile 3 past X=48\" seam (aligned with Left Hive Leg). B3: Rear on Y=144\", East bumper 1/4\" inside Tile 34 before X=96\" seam.", C_TEAL),
            Triple("R4 / B1 — X=72\" CENTER-SEAM STRAIGHT (Tile 33 or Tile 4)", "Press rear bumper flat on wall. R4 (Red Far): East side FLUSH on right seam of Tile 33 (X=72\", center 63.25\"). B1 (Blue Aud): West side FLUSH on left seam of Tile 4 (X=72\", center 80.75\").", C_PURPLE)
        )
        for ((idx, item) in guides.withIndex()) {
            val gx = MARGIN + 26 + (idx % 2) * (miniW + 24)
            val gy = y + 62 + (idx / 2) * (miniH + 18)
            drawCard(g, gx, gy, miniW, miniH, accent = item.third, bg = C_BG)
            g.drawString(item.first, gx + 22, gy + 30, fontSans(true, 18), C_NAVY)
            drawWrappedText(g, item.second, gx + 22, gy + 58, miniW - 36, 23, fontSans(false, 16), C_SLATE)
        }
        y += diagH + 28

        val remH = PAGE_H - 76 - y
        drawCard(g, MARGIN, y, fullW, remH, accent = C_AMBER, bg = Rgb(255, 251, 235))
        g.drawString("Important: BIOBUZZ Match-Reset Hive Orientation & Pinpoint INIT Behavior", MARGIN + 26, y + 38, fontSans(true, 22), C_NAVY)
        val tips = listOf(
            "• Match-Reset Upright Hive Cell: At match start (before any Hive tip), RED's upright open cell faces AUDIENCE (Y < 72\") and BLUE's upright open cell faces FAR_SIDE (Y > 72\"). Starting on RED + AUDIENCE (R1/R2) or BLUE + FAR_SIDE (B3/B4) gives an immediate C1 shot with zero opposite-side reroute!",
            "• What if Partner Forces You to the Other Wall? If you start RED + FAR_SIDE (R3/R4) or BLUE + AUDIENCE (B1/B2) with Strict AprilTag = ON, the robot checks the near side for 1.0s; if that cell isn't upright yet, it automatically reroutes across the field to the upright side and scores!",
            "• Moving the Robot After Pressing INIT: onInitLoop() calls follower.setPose(getStartPose()) every loop while in INIT. If you change Start Side or C1 Shoot Pos on the menu — OR nudge the robot flush against the wall/seam — Pinpoint updates live until PLAY is pressed!"
        )
        var ty = y + 74
        for (t in tips) {
            ty = drawWrappedText(g, t, MARGIN + 26, ty, fullW - 48, 25, fontSans(false, 16), C_SLATE) + 12
        }
        return g
    }

    // =========================================================================================
    // PAGE 5: PICKUP TARGETS (GARDEN & +3.0" FLOWERS) & SAFE HIGHWAY ROUTING
    // =========================================================================================
    private fun renderPage5PickupsAndRouting(): PdfCanvas {
        val g = newPageCanvas(
            5, 7,
            "BALL PICKUPS & OBSTACLE-SAFE HIGHWAY ROUTING",
            "Flush Two-Wall Corner Gardens • +3.0\" Wall-Seated Flower Scoops • Highway & Crosswalk Lanes"
        )
        var y = 158
        val fullW = PAGE_W - 2 * MARGIN
        val mapSize = 820
        val rightW = fullW - mapSize - 26

        drawFieldBase(g, MARGIN, y, mapSize, showTileNumbers = false, showHighways = true) { fx, fy ->
            drawPill(g, "WEST X=26.5\"", (fx(26.5) - 62).toInt(), (fy(72.0) - 14).toInt(), C_TEAL.withAlpha(225), C_WHITE, 13)
            drawPill(g, "CENTER X=72.0\"", (fx(72.0) - 68).toInt(), (fy(56.0) - 14).toInt(), C_TEAL.withAlpha(225), C_WHITE, 13)
            drawPill(g, "EAST X=117.5\"", (fx(117.5) - 62).toInt(), (fy(72.0) - 14).toInt(), C_TEAL.withAlpha(225), C_WHITE, 13)
            drawPill(g, "SOUTH Y=26.5\"", (fx(62.0) - 55).toInt(), (fy(26.5) - 14).toInt(), C_PURPLE.withAlpha(225), C_WHITE, 13)
            drawPill(g, "NORTH Y=117.5\"", (fx(62.0) - 55).toInt(), (fy(117.5) - 14).toInt(), C_PURPLE.withAlpha(225), C_WHITE, 13)

            drawRobotFootprint(g, fx, fy, AutoRoutePlanner.RED_GARDEN_POSE, C_RED.withAlpha(215), Rgb(127, 29, 29), "RED GDN")
            drawRobotFootprint(g, fx, fy, AutoRoutePlanner.BLUE_GARDEN_POSE, C_BLUE.withAlpha(215), Rgb(30, 58, 138), "BLUE GDN")

            val flowers = listOf(
                Triple(1, "F1 RED_PARK", true),
                Triple(2, "F2 BLUE_GDN", false),
                Triple(3, "F3 BLUE_PARK", false),
                Triple(4, "F4 RED_GDN", true)
            )
            for ((num, lbl, isRed) in flowers) {
                val app = AutoRoutePlanner.getFlowerApproachPose(num)
                val scp = AutoRoutePlanner.getFlowerScoopPose(num)
                g.drawLine(fx(app.x()), fy(app.y()), fx(scp.x()), fy(scp.y()), Rgb(234, 179, 8, 220), 3.2)
                g.fillCircle(fx(app.x()), fy(app.y()), 6.0, Rgb(234, 179, 8))
                drawRobotFootprint(
                    g, fx, fy, scp,
                    fill = (if (isRed) C_RED else C_BLUE).withAlpha(200),
                    stroke = if (isRed) Rgb(127, 29, 29) else Rgb(30, 58, 138),
                    label = lbl,
                    scooperDown = true
                )
            }
        }

        val rx = MARGIN + mapSize + 26
        drawCard(g, rx, y, rightW, 402, accent = C_AMBER)
        g.drawString("Flush Wall-Seated Pickup Mechanics", rx + 24, y + 36, fontSans(true, 21), C_NAVY)
        val mechText = listOf(
            "• Corner Gardens (Pre-Running Intake + 1.1s Dwell): Intake turns ON immediately during transit to GARDEN (with feeder servos closed), glides in via 1.0\" off-wall alignment so side bumpers never scrape, and seats FLUSH against both corner walls (+0.16 fwd, -0.16 str) for 1.1s at (8.75, 8.50, 270°) (Red) or (135.25, 135.50, 90°) (Blue) to collect 4x Yellow Pollen.",
            "• Perimeter Flowers (+3.0\" Scoop): Robot stages on the highway (>12\" clearance), lowers the +3.0\" front scoop (200ms, 0.55× speed), advances 15.0\" straight to 11.50\" from the wall (132.50\"/11.50\") so the scoop reaches through the Flower's 3.57\" floor gap FLUSH (0.00\") against the wall (900ms dwell at +0.16 fwd), then backs out 15.0\" (0.70× speed) BEFORE raising!"
        )
        var my = y + 68
        for (m in mechText) {
            my = drawWrappedText(g, m, rx + 24, my, rightW - 42, 24, fontSans(false, 16), C_SLATE) + 12
        }

        val rCard2Y = y + 418
        drawCard(g, rx, rCard2Y, rightW, mapSize - 418, accent = C_TEAL)
        g.drawString("Highway + Crosswalk Architecture", rx + 24, rCard2Y + 36, fontSans(true, 21), C_NAVY)
        val routeText = listOf(
            "• CORRIDOR (X = 26.5\" Red / X = 117.5\" Blue): Stays in your outer alliance lane between perimeter Flowers (5.0\") and Hive Legs (X=48\"/96\"). Fastest route for Gardens & side Flowers and keeps Center Tunnel free for your partner!",
            "• CENTER (X = 72.0\"): Cuts straight under the Center Hive (46.0\" wide gap between X=49\" and X=95\" legs). Ideal when your partner occupies the outer corridor or when crossing near center.",
            "• Zero-Stop Holonomic Turns: Rotations happen concurrently along the longest spin-safe highway segment (>= +3.30\" 360° clearance) — never inside tight wall/flower/hive pockets."
        )
        var rty = rCard2Y + 68
        for (rt in routeText) {
            rty = drawWrappedText(g, rt, rx + 24, rty, rightW - 42, 24, fontSans(false, 16), C_SLATE) + 10
        }

        y += mapSize + 24
        g.drawString("All Alliance-Valid Pickup Targets (C2, C3, and C4)", MARGIN, y + 20, fontSans(true, 22), C_NAVY)
        y += 32

        val targetRows = listOf(
            listOf("GARDEN (Red)", "RED", "(26.5\", 26.5\", 270°)", "(8.75\", 8.50\", 270°)", "4x Yellow Pollen — Red Corner Garden (Flush X=0, Y=0)"),
            listOf("RED_GARDEN_SIDE (Flower 4)", "RED", "(26.5\", 47.0\", 180°)", "(11.50\", 47.0\", 180°)", "4x Yellow Pollen — Left Wall Flower (+3.0\" scoop flush X=0)"),
            listOf("RED_PARK_SIDE (Flower 1)", "RED", "(46.8\", 117.5\", 90°)", "(46.8\", 132.50\", 90°)", "4x Yellow Pollen — Top Wall Flower (+3.0\" scoop flush Y=144)"),
            listOf("GARDEN (Blue)", "BLUE", "(117.5\", 117.5\", 90°)", "(135.25\", 135.50\", 90°)", "4x Yellow Pollen — Blue Corner Garden (Flush X=144, Y=144)"),
            listOf("BLUE_GARDEN_SIDE (Flower 2)", "BLUE", "(117.5\", 94.8\", 0°)", "(132.50\", 94.8\", 0°)", "4x Yellow Pollen — Right Wall Flower (+3.0\" scoop flush X=144)"),
            listOf("BLUE_PARK_SIDE (Flower 3)", "BLUE", "(94.5\", 26.5\", 270°)", "(94.5\", 11.50\", 270°)", "4x Yellow Pollen — Bottom Wall Flower (+3.0\" scoop flush Y=0)")
        )

        drawTable(
            g = g,
            x = MARGIN,
            y = y,
            colWidths = intArrayOf(300, 95, 235, 245, 519),
            headers = listOf("Menu Target Name", "Alliance", "Staging Pose", "Seated Pickup Pose", "Pollen Collected & Wall Contact"),
            rows = targetRows,
            rowHeight = 46,
            bodyFontSize = 15,
            monoCols = setOf(0, 2, 3),
            rowTint = { idx, _ -> if (idx < 3) Rgb(254, 242, 242) else Rgb(239, 246, 255) }
        )
        return g
    }

    // =========================================================================================
    // PAGE 6: SHOOTING POSES, APRILTAG RECOVERY & HALF-TILE ENDGAME PARKING
    // =========================================================================================
    private fun renderPage6ShootingAprilTagAndPark(): PdfCanvas {
        val g = newPageCanvas(
            6, 7,
            "SHOOTING, APRILTAG VISION & HALF-TILE PARKING",
            "All 8 Shoot Poses • Upright Cell Verification & Opposite-Side Reroute • 12\"×24\" Partner-Safe Park"
        )
        var y = 158
        val fullW = PAGE_W - 2 * MARGIN
        val mapSize = 820
        val rightW = fullW - mapSize - 26

        drawFieldBase(g, MARGIN, y, mapSize, showTileNumbers = false, showHighways = false) { fx, fy ->
            g.drawLine(fx(33.0), fy(26.5), fx(33.0), fy(123.5), C_RED.withAlpha(190), 2.4, 8.0 to 6.0)
            g.drawLine(fx(33.0), fy(92.5), fx(13.75), fy(92.5), C_RED.withAlpha(190), 2.4, 8.0 to 6.0)
            g.drawLine(fx(33.0), fy(123.5), fx(13.75), fy(123.5), C_RED.withAlpha(190), 2.4, 8.0 to 6.0)

            g.drawLine(fx(111.0), fy(20.5), fx(111.0), fy(117.5), C_BLUE.withAlpha(190), 2.4, 8.0 to 6.0)
            g.drawLine(fx(111.0), fy(20.5), fx(130.25), fy(20.5), C_BLUE.withAlpha(190), 2.4, 8.0 to 6.0)
            g.drawLine(fx(111.0), fy(51.5), fx(130.25), fy(51.5), C_BLUE.withAlpha(190), 2.4, 8.0 to 6.0)

            drawRobotFootprint(g, fx, fy, AutoRoutePlanner.RED_PARK_TOP, C_RED.withAlpha(175), Rgb(127, 29, 29), "PK TOP")
            drawRobotFootprint(g, fx, fy, AutoRoutePlanner.RED_PARK_BOTTOM, C_RED.withAlpha(175), Rgb(127, 29, 29), "PK BOT")
            drawRobotFootprint(g, fx, fy, AutoRoutePlanner.BLUE_PARK_TOP, C_BLUE.withAlpha(175), Rgb(30, 58, 138), "PK TOP")
            drawRobotFootprint(g, fx, fy, AutoRoutePlanner.BLUE_PARK_BOTTOM, C_BLUE.withAlpha(175), Rgb(30, 58, 138), "PK BOT")

            for (alliance in AllianceColor.entries) {
                val isRed = alliance == AllianceColor.RED
                for (side in StartSide.entries) {
                    for (sh in ShootPos.entries) {
                        val sp = AutoRoutePlanner.getShootPose(alliance, sh, side)
                        g.drawLine(fx(sp.x()), fy(sp.y()), fx(72.0), fy(72.0), Rgb(34, 197, 94, 155), 1.8, 5.0 to 5.0)
                        val tag = (if (isRed) "R-" else "B-") + (if (sh == ShootPos.ANGLED) "ANG" else "STR")
                        drawRobotFootprint(
                            g, fx, fy, sp,
                            fill = if (isRed) Rgb(185, 28, 28, 205) else Rgb(29, 78, 216, 205),
                            stroke = Rgb(34, 197, 94),
                            label = tag
                        )
                    }
                }
            }
        }

        val rx = MARGIN + mapSize + 26
        drawCard(g, rx, y, rightW, 404, accent = C_GREEN)
        g.drawString("Pre-Spin Flywheels & Upright AprilTag Logic", rx + 24, y + 36, fontSans(true, 21), C_NAVY)
        val visionPts = listOf(
            "• Zero-Wait Flywheel Pre-Spin: Flywheels spin up during C1 wall pull-out, every return-to-shoot transit, and tag-recovery reroutes (minSpinup = 250ms, feed 750ms preload / 1000ms cycles).",
            "• Alliance Upright Tag Filter: Limelight 3A accepts ONLY upright (roll < 90°) tags in 30..37 (RED) or 38..45 (BLUE) and scales RPM automatically with measured tag distance.",
            "• Opposite-Side Auto-Recovery (Strict AprilTag = ON): Waits up to 1.0s for an upright tag on your chosen side. If that cell is tipped down, the robot aborts the shot, traverses to the OPPOSITE side (AUDIENCE <-> FAR_SIDE), locks onto the upright cell, and scores!"
        )
        var vy = y + 68
        for (vp in visionPts) {
            vy = drawWrappedText(g, vp, rx + 24, vy, rightW - 42, 24, fontSans(false, 16), C_SLATE) + 10
        }

        val pCardY = y + 422
        drawCard(g, rx, pCardY, rightW, mapSize - 422, accent = C_BLUE)
        g.drawString("12\"×24\" Half-Tile Park & Partner Bypass", rx + 24, pCardY + 36, fontSans(true, 21), C_NAVY)
        val parkPts = listOf(
            "• Half-Tile Park Geometry: Red Park is ONLY X = 0..12\", Y = 96..120\" (left half of Tile 25, midline Y = 108\"). Blue Park is ONLY X = 132..144\", Y = 24..48\" (right half of Tile 12, midline Y = 36\").",
            "• Reliable 7.0\" × 5.0\" Coverage (35 sq in): Seats 7.0\" deep in X (5.0\" off outer wall) and 5.0\" deep in Y so drift never misses the zone — while stopping 7.0\" short of the opposite-half midline!",
            "• Wide Partner-Bypass Approach: Approaches along X = 33.0\" (Red) / X = 111.0\" (Blue) before sliding horizontally into our corner — completely avoiding the opposite half and clearing an 18\"×18\" partner! Cutoff stays <= 26.50s."
        )
        var pky = pCardY + 68
        for (pp in parkPts) {
            pky = drawWrappedText(g, pp, rx + 24, pky, rightW - 42, 23, fontSans(false, 16), C_SLATE) + 10
        }

        y += mapSize + 24
        g.drawString("Exact Shoot Poses & Half-Tile Endgame Park Poses Reference", MARGIN, y + 20, fontSans(true, 22), C_NAVY)
        y += 32

        val shootAndParkRows = listOf(
            listOf("RED Shoot — AUDIENCE", "ANGLED: (32.75\", 24.0\", 55.5°)", "STRAIGHT: (57.0\", 14.0\", 90.0°)", "Tags 30–37 (Upright @ Match Start)"),
            listOf("RED Shoot — FAR_SIDE", "ANGLED: (32.75\", 120.0\", 304.5°)", "STRAIGHT: (63.25\", 130.0\", 270.0°)", "Tags 30–37 (Upright after Hive tip)"),
            listOf("BLUE Shoot — FAR_SIDE", "ANGLED: (111.25\", 120.0\", 235.5°)", "STRAIGHT: (87.0\", 130.0\", 270.0°)", "Tags 38–45 (Upright @ Match Start)"),
            listOf("BLUE Shoot — AUDIENCE", "ANGLED: (111.25\", 24.0\", 124.5°)", "STRAIGHT: (80.75\", 14.0\", 90.0°)", "Tags 38–45 (Upright after Hive tip)"),
            listOf("RED Park ([0..12, 96..120])", "BOTTOM_HALF: (13.75\", 92.5\", 90°)", "TOP_HALF: (13.75\", 123.5\", 90°)", "7\"×5\" in park; 7\" from Y=108\" midline"),
            listOf("BLUE Park ([132..144, 24..48])", "BOTTOM_HALF: (130.25\", 20.5\", 270°)", "TOP_HALF: (130.25\", 51.5\", 270°)", "7\"×5\" in park; 7\" from Y=36\" midline")
        )

        drawTable(
            g = g,
            x = MARGIN,
            y = y,
            colWidths = intArrayOf(310, 365, 365, 354),
            headers = listOf("Category / Zone", "Option A Pose (X, Y, H°)", "Option B Pose (X, Y, H°)", "Vision / Partner Notes"),
            rows = shootAndParkRows,
            rowHeight = 46,
            bodyFontSize = 15,
            monoCols = setOf(1, 2),
            rowTint = { idx, _ ->
                when (idx) {
                    0, 1, 4 -> Rgb(254, 242, 242)
                    else -> Rgb(239, 246, 255)
                }
            }
        )
        return g
    }

    // =========================================================================================
    // PAGE 7: 4TH CYCLE TIMING ASSESSMENT & VERIFIED MATCH STRATEGY PLAYBOOK
    // =========================================================================================
    private fun renderPage7FourCyclePlaybook(fourCycle: FourCycleSummary): PdfCanvas {
        val g = newPageCanvas(
            7, 7,
            "4-CYCLE (16-POLLEN) TIMING & MATCH PLAYBOOK",
            "Closed-Loop 4th Cycle Trajectory • Split Timings Under 26.50s Park Cutoff • Ready-to-Dial Match Presets"
        )
        var y = 158
        val fullW = PAGE_W - 2 * MARGIN
        val mapSize = 790
        val rightW = fullW - mapSize - 26

        val redRes = fourCycle.redSweep
        val blueRes = fourCycle.blueSweep

        drawFieldBase(g, MARGIN, y, mapSize, showTileNumbers = false, showHighways = true) { fx, fy ->
            val redPts = redRes.frames.map { fx(it.x) to fy(it.y) }
            g.drawPolyline(redPts, C_RED.withAlpha(225), 3.6)

            val bluePts = blueRes.frames.map { fx(it.x) to fy(it.y) }
            g.drawPolyline(bluePts, C_BLUE.withAlpha(210), 3.2, 8.0 to 5.0)

            drawRobotFootprint(
                g, fx, fy,
                AutoRoutePlanner.getStartPose(AllianceColor.RED, StartSide.AUDIENCE, ShootPos.ANGLED),
                C_RED.withAlpha(145), Rgb(127, 29, 29), "R-START"
            )
            drawRobotFootprint(
                g, fx, fy,
                AutoRoutePlanner.RED_PARK_TOP,
                C_RED.withAlpha(225), Rgb(34, 197, 94), "R-PARK"
            )
            drawRobotFootprint(
                g, fx, fy,
                AutoRoutePlanner.getStartPose(AllianceColor.BLUE, StartSide.FAR_SIDE, ShootPos.ANGLED),
                C_BLUE.withAlpha(145), Rgb(30, 58, 138), "B-START"
            )
            drawRobotFootprint(
                g, fx, fy,
                AutoRoutePlanner.BLUE_PARK_BOTTOM,
                C_BLUE.withAlpha(225), Rgb(34, 197, 94), "B-PARK"
            )
        }

        val rx = MARGIN + mapSize + 26
        drawCard(g, rx, y, rightW, mapSize, accent = C_GREEN)
        g.drawString("4-Cycle 16-Pollen Timing Assessment", rx + 24, y + 38, fontSans(true, 22), C_NAVY)

        var ry = drawWrappedText(
            g,
            "YES — A full 4th cycle fits cleanly inside the 30.0s autonomous window WITHOUT pushing back the 26.50s parking cutoff!",
            rx + 24, y + 72, rightW - 44, 24, fontSans(true, 17), C_GREEN
        ) + 12

        ry = drawWrappedText(
            g,
            "Flagship Red 4-Cycle Sweep Splits (${String.format(Locale.US, "%.2fs", redRes.completionTimeSec)} total, ${redRes.shotsCompleted}/4 shots = 16 Pollen):",
            rx + 24, ry, rightW - 44, 24, fontSans(true, 17), C_NAVY
        ) + 6

        for (shotLine in redRes.ballsScoredSummary) {
            ry = drawWrappedText(g, "• $shotLine", rx + 26, ry, rightW - 48, 21, fontMono(true, 13), C_SLATE) + 6
        }
        ry = drawWrappedText(
            g,
            String.format(
                Locale.US,
                "• Endgame Park (TOP_HALF): Settled @ %.2fs (Cutoff <= 26.50s; Preempted = %s)",
                redRes.completionTimeSec, if (redRes.preemptedBy265Cutoff) "YES" else "NO"
            ),
            rx + 26, ry + 4, rightW - 48, 21, fontMono(true, 13), C_BLUE
        ) + 16

        g.drawLine(rx + 24, ry - 6, rx + rightW - 24, ry - 6, C_BORDER, 1.4)
        ry += 18

        val safetyNotes = listOf(
            "• Matrix Coverage: Verified ${fourCycle.totalFourCycleRuns} 4-cycle sweep variants (${fourCycle.fullFourShotCount}/${fourCycle.totalFourCycleRuns} fire all 4 shots before cutoff; ${String.format(Locale.US, "%.2fs–%.2fs", fourCycle.minFinishSec, fourCycle.maxFinishSec)} total time; 100% parked before 30.0s).",
            "• Optimal 4-Cycle Order: Score C1 Preload (4x Pollen) -> C2 GARDEN (4x Pollen) -> C3 Near-Side Flower (4x Pollen) -> C4 Far-Side Flower (4x Pollen) -> Shoot on Park Side -> 1.7s slide into adjacent Half-Tile Park!",
            "• Built-In Safety Net: EMERGENCY_PARK_CUTOFF_MS = 26_500L and estimateSafeParkTimeMs remain 100% intact. If a start delay or opposite-side tag reroute pushes C4 past ~25–26.5s, the supervisor safely backs out of any flower and parks on time!"
        )
        for (sn in safetyNotes) {
            ry = drawWrappedText(g, sn, rx + 24, ry, rightW - 44, 23, fontSans(false, 15), C_SLATE) + 10
        }

        y += mapSize + 24
        g.drawString("5 Verified Match Strategy Recipes (Dial Directly on Driver Hub in INIT)", MARGIN, y + 20, fontSans(true, 22), C_NAVY)
        y += 32

        val presetRows = listOf(
            listOf(
                "RED 4-Cycle Full Sweep (16 Pollen)",
                "AUD • 0s • ANGLED",
                "C2: GARDEN (CORR, AUD, ANG)",
                "C3: RED_GDN_SIDE (CORR, AUD, ANG)",
                "C4: RED_PARK_SIDE (CORR, FAR, ANG)",
                "TOP_HALF (CORR) • ~${String.format(Locale.US, "%.1fs", redRes.completionTimeSec)}"
            ),
            listOf(
                "BLUE 4-Cycle Full Sweep (16 Pollen)",
                "FAR • 0s • ANGLED",
                "C2: GARDEN (CORR, FAR, ANG)",
                "C3: BLUE_GDN_SIDE (CORR, FAR, ANG)",
                "C4: BLUE_PARK_SIDE (CORR, AUD, ANG)",
                "BOTTOM_HALF (CORR) • ~${String.format(Locale.US, "%.1fs", blueRes.completionTimeSec)}"
            ),
            listOf(
                "Standard 3-Cycle Safe (12 Pollen)",
                "AUD/FAR • 0s • ANG",
                "C2: GARDEN (CORR, Same, STR)",
                "C3: PARK_SIDE Flw (CNTR, Opp, STR)",
                "C4: NONE",
                "BOTTOM/TOP • ~21.8s–24.2s"
            ),
            listOf(
                "Outer-Lane Partner Safe (12 Pollen)",
                "AUD/FAR • 0s • ANG",
                "C2: GARDEN (CORR, Same, ANG)",
                "C3: GDN_SIDE Flw (CORR, Same, ANG)",
                "C4: NONE",
                "BOTTOM/TOP (CORR) • ~18.5s"
            ),
            listOf(
                "Partner Delay 2-Cycle (8 Pollen)",
                "Any • 5–10s • STR",
                "C2: GARDEN (CORR, Same, STR)",
                "C3: NONE",
                "C4: NONE",
                "Opposite Partner Half • <26.5s"
            )
        )

        drawTable(
            g = g,
            x = MARGIN,
            y = y,
            colWidths = intArrayOf(275, 180, 235, 250, 255, 199),
            headers = listOf("Strategy Preset", "Start / C1", "Cycle 2", "Cycle 3", "Cycle 4", "Endgame Park & Time"),
            rows = presetRows,
            rowHeight = 50,
            bodyFontSize = 14,
            monoCols = setOf(1, 2, 3, 4),
            rowTint = { idx, _ ->
                when (idx) {
                    0 -> Rgb(254, 242, 242)
                    1 -> Rgb(239, 246, 255)
                    else -> null
                }
            }
        )
        return g
    }

    // =========================================================================================
    // PURE JDK VECTOR PDF 1.4 ENCODER (Built-in Type1 Fonts + Alpha ExtGStates + FlateDecode)
    // =========================================================================================
    private fun encodeVectorPdf(pages: List<PdfCanvas>): ByteArray {
        val out = ByteArrayOutputStream(256 * 1024)
        val offsets = mutableMapOf<Int, Int>()

        fun writeAscii(s: String) {
            out.write(s.toByteArray(StandardCharsets.ISO_8859_1))
        }

        fun startObj(id: Int) {
            offsets[id] = out.size()
            writeAscii("$id 0 obj\n")
        }

        fun endObj() {
            writeAscii("\nendobj\n")
        }

        // PDF 1.4 binary header
        out.write(
            byteArrayOf(
                0x25, 0x50, 0x44, 0x46, 0x2D, 0x31, 0x2E, 0x34, 0x0A,
                0x25, 0xE2.toByte(), 0xE3.toByte(), 0xCF.toByte(), 0xD3.toByte(), 0x0A
            )
        )

        // Object layout:
        // 1: Catalog
        // 2: Pages
        // 3..6: Fonts F1..F4 (Helvetica, Helvetica-Bold, Courier, Courier-Bold)
        // 7: Shared Resources dictionary (Fonts + ExtGStates GS5..GS100)
        // 8 + i*2: Page i, 9 + i*2: Content Stream i
        // Last: Info dictionary
        val pageCount = pages.size
        val firstPageObj = 8
        val pageObjIds = (0 until pageCount).map { firstPageObj + it * 2 }
        val infoObjId = firstPageObj + pageCount * 2
        val totalObjs = infoObjId + 1

        startObj(1)
        writeAscii("<< /Type /Catalog /Pages 2 0 R >>")
        endObj()

        startObj(2)
        val kids = pageObjIds.joinToString(" ") { "$it 0 R" }
        writeAscii("<< /Type /Pages /Kids [ $kids ] /Count $pageCount >>")
        endObj()

        val fontDefs = listOf(
            3 to "Helvetica",
            4 to "Helvetica-Bold",
            5 to "Courier",
            6 to "Courier-Bold"
        )
        for ((id, baseFont) in fontDefs) {
            startObj(id)
            writeAscii("<< /Type /Font /Subtype /Type1 /BaseFont /$baseFont /Encoding /WinAnsiEncoding >>")
            endObj()
        }

        startObj(7)
        val gsEntries = (1..20).joinToString(" ") { step ->
            val pct = step * 5
            val aStr = String.format(Locale.US, "%.2f", step / 20.0)
            "/GS$pct << /Type /ExtGState /ca $aStr /CA $aStr >>"
        }
        writeAscii(
            "<< /Font << /F1 3 0 R /F2 4 0 R /F3 5 0 R /F4 6 0 R >> " +
                "/ExtGState << $gsEntries >> >>"
        )
        endObj()

        for ((idx, page) in pages.withIndex()) {
            val pageObjId = firstPageObj + idx * 2
            val contentObjId = pageObjId + 1

            startObj(pageObjId)
            writeAscii(
                "<< /Type /Page /Parent 2 0 R /MediaBox [ 0 0 612 792 ] " +
                    "/Resources 7 0 R /Contents $contentObjId 0 R >>"
            )
            endObj()

            val compressed = deflateBytes(page.toContentBytes())
            startObj(contentObjId)
            writeAscii("<< /Filter /FlateDecode /Length ${compressed.size} >>\nstream\n")
            out.write(compressed)
            writeAscii("\nendstream")
            endObj()
        }

        startObj(infoObjId)
        writeAscii(
            "<< /Title (FTC BIOBUZZ Universal Autonomous Operations Manual) " +
                "/Author (FTC Team Quickstart) " +
                "/Subject (Autonomous Configuration, Menu Selection, Starting Positions, 4-Cycle Playbook, and Half-Tile Parking) " +
                "/Creator (AutoManualPdfGenerator) >>"
        )
        endObj()

        val xrefOffset = out.size()
        writeAscii("xref\n0 $totalObjs\n")
        writeAscii("0000000000 65535 f \n")
        for (id in 1 until totalObjs) {
            val off = offsets[id] ?: error("Missing PDF object offset for $id")
            writeAscii(String.format(Locale.US, "%010d 00000 n \n", off))
        }

        writeAscii(
            "trailer\n<< /Size $totalObjs /Root 1 0 R /Info $infoObjId 0 R >>\n" +
                "startxref\n$xrefOffset\n%%EOF\n"
        )
        return out.toByteArray()
    }

    private fun deflateBytes(raw: ByteArray): ByteArray {
        val deflater = Deflater(Deflater.BEST_COMPRESSION)
        deflater.setInput(raw)
        deflater.finish()
        val bos = ByteArrayOutputStream(raw.size / 2)
        val buf = ByteArray(16_384)
        while (!deflater.finished()) {
            val n = deflater.deflate(buf)
            if (n > 0) bos.write(buf, 0, n)
        }
        deflater.end()
        return bos.toByteArray()
    }
}
