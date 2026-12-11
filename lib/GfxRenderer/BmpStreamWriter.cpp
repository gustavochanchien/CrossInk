#include "BmpStreamWriter.h"

#ifdef ARDUINO
#include <Arduino.h>
#endif
#include <Logging.h>
#include <Memory.h>
#include <Print.h>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>

#include <algorithm>
#include <cstring>

#include "BitmapHelpers.h"

namespace {

void putLe16(uint8_t* dst, const uint16_t value) {
  dst[0] = static_cast<uint8_t>(value & 0xFF);
  dst[1] = static_cast<uint8_t>((value >> 8) & 0xFF);
}

void putLe32(uint8_t* dst, const uint32_t value) {
  dst[0] = static_cast<uint8_t>(value & 0xFF);
  dst[1] = static_cast<uint8_t>((value >> 8) & 0xFF);
  dst[2] = static_cast<uint8_t>((value >> 16) & 0xFF);
  dst[3] = static_cast<uint8_t>((value >> 24) & 0xFF);
}

bool writeBmpHeader(Print& bmpOut, const int width, const int height, const bool oneBit) {
  const int bitsPerPixel = oneBit ? 1 : 2;
  const int colors = 1 << bitsPerPixel;
  const int bytesPerRow = (width * bitsPerPixel + 31) / 32 * 4;
  const int imageSize = bytesPerRow * height;
  const uint32_t headerSize = 54 + colors * 4;
  const uint32_t fileSize = headerSize + imageSize;

  uint8_t header[70] = {};
  header[0] = 'B';
  header[1] = 'M';
  putLe32(header + 2, fileSize);
  putLe32(header + 10, headerSize);
  putLe32(header + 14, 40);
  putLe32(header + 18, static_cast<uint32_t>(width));
  putLe32(header + 22, static_cast<uint32_t>(-height));
  putLe16(header + 26, 1);
  putLe16(header + 28, static_cast<uint16_t>(bitsPerPixel));
  putLe32(header + 34, static_cast<uint32_t>(imageSize));
  putLe32(header + 38, 2835);
  putLe32(header + 42, 2835);
  putLe32(header + 46, static_cast<uint32_t>(colors));
  putLe32(header + 50, static_cast<uint32_t>(colors));

  for (int i = 0; i < colors; ++i) {
    const auto gray = static_cast<uint8_t>(i * (oneBit ? 255 : 85));
    const size_t off = 54 + static_cast<size_t>(i) * 4;
    header[off] = gray;
    header[off + 1] = gray;
    header[off + 2] = gray;
    header[off + 3] = 0;
  }
  return bmpOut.write(header, headerSize) == headerSize;
}

}  // namespace

bool calculateBmpOutputSize(const int sourceWidth, const int sourceHeight, const int targetWidth,
                            const int targetHeight, const bool crop, int& outputWidth, int& outputHeight) {
  if (sourceWidth <= 0 || sourceHeight <= 0) return false;

  outputWidth = sourceWidth;
  outputHeight = sourceHeight;
  if (targetWidth <= 0 || targetHeight <= 0 || (sourceWidth == targetWidth && sourceHeight == targetHeight)) {
    return true;
  }

  const float scaleToFitWidth = static_cast<float>(targetWidth) / sourceWidth;
  const float scaleToFitHeight = static_cast<float>(targetHeight) / sourceHeight;
  const float scale = crop ? std::max(scaleToFitWidth, scaleToFitHeight) : std::min(scaleToFitWidth, scaleToFitHeight);
  outputWidth = std::max(1, static_cast<int>(sourceWidth * scale));
  outputHeight = std::max(1, static_cast<int>(sourceHeight * scale));
  return true;
}

BmpStreamWriter::BmpStreamWriter() = default;
BmpStreamWriter::~BmpStreamWriter() {
  if (!writeFailed) flush();
}

bool BmpStreamWriter::flush() {
  if (!output || outBufUsed == 0) return true;
  const size_t n = outBufUsed;
  outBufUsed = 0;
  if (output->write(outBuf.get(), n) != n) {
    writeFailed = true;
    return false;
  }
  return true;
}

bool BmpStreamWriter::begin(Print& output, const int width, const int height, const bool oneBit,
                            const bool originalThresholds) {
  if (width <= 0 || height <= 0) return false;

  this->output = &output;
  this->width = width;
  this->height = height;
  this->oneBit = oneBit;
  outBufUsed = 0;
  outBufAttempted = false;
  writeFailed = false;
  outBuf.reset();
#ifdef ARDUINO
  lastYieldMs = millis();
#endif
  bytesPerRow = (width * (oneBit ? 1 : 2) + 31) / 32 * 4;

  packedRow = makeUniqueNoThrow<uint8_t[]>(bytesPerRow);
  if (!packedRow) {
    LOG_ERR("BMP", "OOM: BMP row buffer (%d bytes)", bytesPerRow);
    return false;
  }

  if (oneBit) {
    atkinson1BitDitherer = makeUniqueNoThrow<Atkinson1BitDitherer>(width);
    if (!atkinson1BitDitherer || !atkinson1BitDitherer->isValid()) {
      LOG_ERR("BMP", "OOM: 1-bit ditherer");
      return false;
    }
  } else {
    atkinsonDitherer = makeUniqueNoThrow<AtkinsonDitherer>(width, originalThresholds);
    if (!atkinsonDitherer || !atkinsonDitherer->isValid()) {
      LOG_ERR("BMP", "OOM: 2-bit ditherer");
      return false;
    }
  }

  if (!writeBmpHeader(output, width, height, oneBit)) {
    LOG_ERR("BMP", "Failed to write BMP header");
    return false;
  }
  return true;
}

bool BmpStreamWriter::writeRow(const uint8_t* grayRow, const int y) {
  if (!output || !grayRow || y < 0 || y >= height) return false;
  memset(packedRow.get(), 0, bytesPerRow);

  if (oneBit) {
    for (int x = 0; x < width; x++) {
      packedRow[x / 8] |= atkinson1BitDitherer->processPixel(grayRow[x], x) << (7 - x % 8);
    }
    atkinson1BitDitherer->nextRow();
  } else {
    for (int x = 0; x < width; x++) {
      const uint8_t gray = adjustPixel(grayRow[x]);
      packedRow[(x * 2) / 8] |= atkinsonDitherer->processPixel(gray, x) << (6 - (x * 2) % 8);
    }
    atkinsonDitherer->nextRow();
  }

  const size_t rowBytes = static_cast<size_t>(bytesPerRow);
  // Lazily allocate the optional 2 KB batch buffer on first row write, after all required
  // decoder, ditherer, and scaler buffers are already resident.
  if (!outBufAttempted) {
    outBufAttempted = true;
    if (rowBytes <= OUTPUT_BUFFER_SIZE) {
      outBuf = makeUniqueNoThrow<uint8_t[]>(OUTPUT_BUFFER_SIZE);
    }
  }
  if (outBuf) {
    if (outBufUsed + rowBytes > OUTPUT_BUFFER_SIZE && !flush()) {
      LOG_ERR("BMP", "Failed to flush rows before %d", y);
      return false;
    }
    uint8_t* const outPtr = outBuf.get();
    memcpy(outPtr + outBufUsed, packedRow.get(), rowBytes);
    outBufUsed += rowBytes;
    if (y == height - 1 && !flush()) {
      LOG_ERR("BMP", "Failed to flush final row %d", y);
      return false;
    }
  } else if (output->write(packedRow.get(), rowBytes) != rowBytes) {
    writeFailed = true;
    LOG_ERR("BMP", "Failed to write row %d", y);
    return false;
  }
#ifdef ARDUINO
  const uint32_t now = millis();
  if (now - lastYieldMs >= 250) {
    lastYieldMs = now;
    vTaskDelay(1);
  }
#endif
  return true;
}

uint8_t* BmpStreamWriter::getScratchRow() {
  if (!scratchRow) {
    scratchRow = makeUniqueNoThrow<uint8_t[]>(width);
    if (!scratchRow) LOG_ERR("BMP", "OOM: scaled row buffer (%d bytes)", width);
  }
  return scratchRow.get();
}

bool GrayRowScaler::begin(const int sourceWidth, const int sourceHeight, BmpStreamWriter& output) {
  if (sourceWidth <= 0 || sourceHeight <= 0) return false;

  this->sourceWidth = sourceWidth;
  outputWidth = output.getWidth();
  outputHeight = output.getHeight();
  this->output = &output;

  if (sourceWidth == outputWidth && sourceHeight == outputHeight) return true;

  scaleX = (static_cast<uint32_t>(sourceWidth) << 16) / outputWidth;
  scaleY = (static_cast<uint32_t>(sourceHeight) << 16) / outputHeight;
  nextOutputBoundary = scaleY;
  rowSums = makeUniqueNoThrow<uint32_t[]>(outputWidth);
  if (!rowSums) {
    LOG_ERR("BMP", "OOM: scaling accumulator (%u bytes)", outputWidth * sizeof(uint32_t));
    return false;
  }
  if (!output.getScratchRow()) return false;
  return true;
}

bool GrayRowScaler::writeRow(const uint8_t* sourceRow, const int sourceY) {
  if (!output || !sourceRow) return false;
  if (!rowSums) return output->writeRow(sourceRow, sourceY);

  for (int outputX = 0; outputX < outputWidth; outputX++) {
    const int sourceStart = (static_cast<uint32_t>(outputX) * scaleX) >> 16;
    int sourceEnd = (static_cast<uint32_t>(outputX + 1) * scaleX) >> 16;
    if (sourceEnd > sourceWidth) sourceEnd = sourceWidth;
    if (sourceEnd <= sourceStart) sourceEnd = sourceStart + 1;
    for (int sourceX = sourceStart; sourceX < sourceEnd; sourceX++) rowSums[outputX] += sourceRow[sourceX];
  }
  accumulatedSourceRows++;

  const uint32_t sourceBoundary = static_cast<uint32_t>(sourceY + 1) << 16;
  while (sourceBoundary >= nextOutputBoundary && currentOutputY < outputHeight) {
    uint8_t* outputRow = output->getScratchRow();
    for (int outputX = 0; outputX < outputWidth; outputX++) {
      const int sourceStart = (static_cast<uint32_t>(outputX) * scaleX) >> 16;
      int sourceEnd = (static_cast<uint32_t>(outputX + 1) * scaleX) >> 16;
      if (sourceEnd > sourceWidth) sourceEnd = sourceWidth;
      if (sourceEnd <= sourceStart) sourceEnd = sourceStart + 1;
      outputRow[outputX] = rowSums[outputX] / ((sourceEnd - sourceStart) * accumulatedSourceRows);
    }
    if (!output->writeRow(outputRow, currentOutputY++)) return false;

    nextOutputBoundary = static_cast<uint32_t>(currentOutputY + 1) * scaleY;
    if (sourceBoundary >= nextOutputBoundary) continue;
    memset(rowSums.get(), 0, outputWidth * sizeof(uint32_t));
    accumulatedSourceRows = 0;
  }
  return true;
}
