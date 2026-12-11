#pragma once

#include <cstdint>
#include <memory>

class Atkinson1BitDitherer;
class AtkinsonDitherer;
class Print;

bool calculateBmpOutputSize(int sourceWidth, int sourceHeight, int targetWidth, int targetHeight, bool crop,
                            int& outputWidth, int& outputHeight);

class BmpStreamWriter {
 public:
  BmpStreamWriter();
  ~BmpStreamWriter();

  BmpStreamWriter(const BmpStreamWriter&) = delete;
  BmpStreamWriter& operator=(const BmpStreamWriter&) = delete;

  bool begin(Print& output, int width, int height, bool oneBit, bool originalThresholds = false);
  bool writeRow(const uint8_t* grayRow, int y);
  bool flush();

  int getWidth() const { return width; }
  int getHeight() const { return height; }
  uint8_t* getScratchRow();

 private:
  static constexpr size_t OUTPUT_BUFFER_SIZE = 2048;
  Print* output{nullptr};
  int width{0};
  int height{0};
  int bytesPerRow{0};
  bool oneBit{false};
  bool outBufAttempted{false};
  bool writeFailed{false};
#ifdef ARDUINO
  uint32_t lastYieldMs{0};
#endif
  size_t outBufUsed{0};
  std::unique_ptr<uint8_t[]> outBuf;
  std::unique_ptr<uint8_t[]> packedRow;
  std::unique_ptr<uint8_t[]> scratchRow;
  std::unique_ptr<AtkinsonDitherer> atkinsonDitherer;
  std::unique_ptr<Atkinson1BitDitherer> atkinson1BitDitherer;
};

class GrayRowScaler {
 public:
  bool begin(int sourceWidth, int sourceHeight, BmpStreamWriter& output);
  bool writeRow(const uint8_t* sourceRow, int sourceY);

 private:
  int sourceWidth{0};
  int outputWidth{0};
  int outputHeight{0};
  uint32_t scaleX{0};
  uint32_t scaleY{0};
  uint32_t nextOutputBoundary{0};
  int currentOutputY{0};
  int accumulatedSourceRows{0};
  BmpStreamWriter* output{nullptr};
  std::unique_ptr<uint32_t[]> rowSums;
};
