#include <stdexcept>
#include <cmath>
#include <cctype>

#include "geometry.h"
#include "ntud/ntud-parser.h"

namespace GPS
{

namespace NTUD
{
  using namespace std;

  // Named constants for NTUD format structure
  const char START_SYMBOL = '@';
  const char OPEN_BRACKET = '<';
  const char CLOSE_BRACKET = '>';
  const char FIELD_SEPARATOR = ',';
  const char ENTRY_TERMINATOR = ';';
  const unsigned int FORMAT_CODE_LENGTH = 4;
  const unsigned int CHECKSUM_LENGTH = 2;
  const unsigned int MIN_ENTRY_LENGTH = 5;

  // Named constants for NTUD format codes
  const string FORMAT_NEIL = "NEIL";
  const string FORMAT_DAVE = "DAVID";
  const string FORMAT_ISMA = "ISMAHANE";
const string FORMAT_AZI = "AZI";
  const string FORMAT_AHMAD = "AHMAD";
  const string FORMAT_ROB = "ROB";
  const string FORMAT_JO = "JO";
  const string FORMAT_VISHAL = "VISHAL";

  // Named constants for AZI field indices
  const unsigned int AZI_ALT_INDEX = 1;
  const unsigned int AZI_LAT_INDEX = 2;
  const unsigned int AZI_LAT_BEARING_INDEX = 3;
  const unsigned int AZI_LON_INDEX = 4;
  const unsigned int AZI_LON_BEARING_INDEX = 5;

  // Named constants for AHMAD field indices
  const unsigned int AHMAD_ALT_INDEX = 0;
  const unsigned int AHMAD_LAT_INDEX = 1;
  const unsigned int AHMAD_LAT_BEARING_INDEX = 2;
  const unsigned int AHMAD_LON_INDEX = 3;
  const unsigned int AHMAD_LON_BEARING_INDEX = 4;

  // Named constants for ROB field indices
  const unsigned int ROB_LAT_INDEX = 0;
  const unsigned int ROB_LAT_BEARING_INDEX = 1;
  const unsigned int ROB_LON_INDEX = 2;
  const unsigned int ROB_LON_BEARING_INDEX = 3;
  const unsigned int ROB_ALT_INDEX = 5;

  // Named constants for JO field indices
  const unsigned int JO_LAT_INDEX = 1;
  const unsigned int JO_LAT_BEARING_INDEX = 2;
  const unsigned int JO_LON_INDEX = 3;
  const unsigned int JO_LON_BEARING_INDEX = 4;
  const unsigned int JO_ALT_INDEX = 5;

  // Named constants for VISHAL field indices
  const unsigned int VISHAL_ALT_INDEX = 0;
  const unsigned int VISHAL_LON_INDEX = 1;
  const unsigned int VISHAL_LON_BEARING_INDEX = 2;
  const unsigned int VISHAL_LAT_INDEX = 3;
  const unsigned int VISHAL_LAT_BEARING_INDEX = 4;

  // Min fields for new formats
  const unsigned int AZI_MIN_FIELDS = 6;
  const unsigned int AHMAD_MIN_FIELDS = 5;
  const unsigned int ROB_MIN_FIELDS = 6;
  const unsigned int JO_MIN_FIELDS = 7;
  const unsigned int VISHAL_MIN_FIELDS = 5;
  // Named constants for ISMA field indices
  const unsigned int ISMA_LAT_INDEX = 0;
  const unsigned int ISMA_LAT_BEARING_INDEX = 1;
  const unsigned int ISMA_LON_INDEX = 2;
  const unsigned int ISMA_LON_BEARING_INDEX = 3;
  const unsigned int ISMA_ALT_INDEX = 4;

  // Named constants for NEIL field indices
  const unsigned int NEIL_LAT_INDEX = 0;
  const unsigned int NEIL_LON_INDEX = 1;
  const unsigned int NEIL_ALT_INDEX = 2;

  // Named constants for DAVE field indices
  const unsigned int DAVE_ALT_INDEX = 1;
  const unsigned int DAVE_LAT_INDEX = 2;
  const unsigned int DAVE_LON_INDEX = 3;

  // Named constants for minimum field counts
  const unsigned int NEIL_MIN_FIELDS = 3;
  const unsigned int DAVE_MIN_FIELDS = 4;
  const unsigned int ISMA_MIN_FIELDS = 5;

  // DMS format symbols
  const char DMS_DEGREES_SYMBOL = 'd';
  const char DMS_MINUTES_SYMBOL = 'm';
  const char DMS_SECONDS_SYMBOL = 's';

  // Helper function: parse a DMS coordinate string into a decimal value
  double parseDMS(const string& dmsText)
  {
      string degText = "", minText = "", secText = "";
      string currentlyParsing = "degrees";

      for (char c : dmsText)
      {
          if (currentlyParsing == "degrees")
          {
              if (c == DMS_DEGREES_SYMBOL) currentlyParsing = "minutes";
              else degText += c;
          }
          else if (currentlyParsing == "minutes")
          {
              if (c == DMS_MINUTES_SYMBOL) currentlyParsing = "seconds";
              else minText += c;
          }
          else if (currentlyParsing == "seconds")
          {
              if (c == DMS_SECONDS_SYMBOL) currentlyParsing = "done";
              else secText += c;
          }
          else if (currentlyParsing == "done")
          {
              throw std::domain_error("extra characters after seconds symbol in data field: " + dmsText);
          }
      }

      if (currentlyParsing != "done")
          throw std::domain_error("missing symbols in DMS data field: " + dmsText);

      return fromDMS(stoi(degText), stoi(minText), stoi(secText));
  }

  bool hasValidStructure(string s)
  {
      if (s.size() < MIN_ENTRY_LENGTH) return false;
      if (s[0] != START_SYMBOL) return false;

      unsigned int i = 1;
      while (i < s.size() && isupper(s[i])) ++i;
      if (i < 3) return false;
      if (i == s.size()) return false;
      if (s[i] != OPEN_BRACKET) return false;
      ++i;
      for (; true; ++i)
      {
          if (i == s.size()) return false;
          if (s[i] == START_SYMBOL || s[i] == ENTRY_TERMINATOR || s[i] == OPEN_BRACKET) return false;
          if (s[i] == CLOSE_BRACKET) break;
      }

      if (s.size() < i + CHECKSUM_LENGTH + 2) return false;

      for (unsigned int j = i + 1; j <= i + CHECKSUM_LENGTH; ++j)
      {
          if (!isxdigit(s[j])) return false;
      }

      if (s[i + CHECKSUM_LENGTH + 1] != ENTRY_TERMINATOR) return false;
      if (s.size() != i + CHECKSUM_LENGTH + 2) return false;

      return true;
  }

  unsigned int actualChecksum(std::string s)
  {
      size_t openBracket = s.find(OPEN_BRACKET);
      size_t closeBracket = s.find(CLOSE_BRACKET);
      unsigned int checksum = 0;
      for (size_t i = openBracket + 1; i < closeBracket; ++i)
      {
          checksum ^= static_cast<unsigned int>(s[i]);
      }
      return checksum;
  }

  unsigned int expectedChecksum(std::string s)
  {
      size_t closeBracket = s.find(CLOSE_BRACKET);
      string digits = s.substr(closeBracket + 1, CHECKSUM_LENGTH);
      return static_cast<unsigned int>(stoi(digits, nullptr, 16));
  }

  NTUD::LogEntry parseLogEntry(std::string s)
  {
      NTUD::LogEntry le;
      size_t bracketPos = s.find(OPEN_BRACKET);
      le.format = s.substr(1, bracketPos - 1);

      size_t openBracket = s.find(OPEN_BRACKET);
      size_t closeBracket = s.find(CLOSE_BRACKET);
      string content = s.substr(openBracket + 1, closeBracket - openBracket - 1);

      string field = "";
      for (char c : content)
      {
          if (c == FIELD_SEPARATOR)
          {
              le.fields.push_back(field);
              field = "";
          }
          else
          {
              field += c;
          }
      }
      le.fields.push_back(field);

      return le;
  }

  bool hasCorrectNumberOfFields(LogEntry le)
  {
      string s = le.format;
      unsigned int n = le.fields.size();

      if (s.size() < 2)
          throw std::domain_error("Unrecognised format code: " + s);

      for (unsigned int i = 0; i < FORMAT_CODE_LENGTH; ++i)
          s[i] = toupper(s[i]);

      if (s == FORMAT_DAVE)  return n == DAVE_MIN_FIELDS;
      if (s == FORMAT_ISMA)  return n == ISMA_MIN_FIELDS;
      if (s == FORMAT_AZI)   return n == AZI_MIN_FIELDS;
      if (s == FORMAT_AHMAD) return n == AHMAD_MIN_FIELDS;
      if (s == FORMAT_ROB)   return n == ROB_MIN_FIELDS;
      if (s == FORMAT_JO)    return n >= JO_MIN_FIELDS;
      if (s == FORMAT_VISHAL) return n == VISHAL_MIN_FIELDS;
      throw std::domain_error("Unrecognised format code: " + s);
  }

  Waypoint interpretLogEntry(NTUD::LogEntry le)
  {
      using namespace std;
      double lat, lon, alt;

      try
	{
           if (le.format == FORMAT_DAVE)
          {
              lat = stod(le.fields[DAVE_LAT_INDEX]);
              lon = stod(le.fields[DAVE_LON_INDEX]);
              alt = stod(le.fields[DAVE_ALT_INDEX]);
          }
          else if (le.format == FORMAT_ISMA || le.format == FORMAT_AZI || le.format == FORMAT_AHMAD || le.format == FORMAT_ROB || le.format == FORMAT_JO || le.format == FORMAT_VISHAL)
          {
              unsigned int latIdx, latBearingIdx, lonIdx, lonBearingIdx, altIdx;
              if (le.format == FORMAT_ISMA) {
                  latIdx = ISMA_LAT_INDEX; latBearingIdx = ISMA_LAT_BEARING_INDEX;
                  lonIdx = ISMA_LON_INDEX; lonBearingIdx = ISMA_LON_BEARING_INDEX;
                  altIdx = ISMA_ALT_INDEX;
              } else if (le.format == FORMAT_AZI) {
                  latIdx = AZI_LAT_INDEX; latBearingIdx = AZI_LAT_BEARING_INDEX;
                  lonIdx = AZI_LON_INDEX; lonBearingIdx = AZI_LON_BEARING_INDEX;
                  altIdx = AZI_ALT_INDEX;
              } else if (le.format == FORMAT_AHMAD) {
                  latIdx = AHMAD_LAT_INDEX; latBearingIdx = AHMAD_LAT_BEARING_INDEX;
                  lonIdx = AHMAD_LON_INDEX; lonBearingIdx = AHMAD_LON_BEARING_INDEX;
                  altIdx = AHMAD_ALT_INDEX;
              } else if (le.format == FORMAT_ROB) {
                  latIdx = ROB_LAT_INDEX; latBearingIdx = ROB_LAT_BEARING_INDEX;
                  lonIdx = ROB_LON_INDEX; lonBearingIdx = ROB_LON_BEARING_INDEX;
                  altIdx = ROB_ALT_INDEX;
              } else if (le.format == FORMAT_JO) {
                  latIdx = JO_LAT_INDEX; latBearingIdx = JO_LAT_BEARING_INDEX;
                  lonIdx = JO_LON_INDEX; lonBearingIdx = JO_LON_BEARING_INDEX;
                  altIdx = JO_ALT_INDEX;
              } else { // VISHAL
                  latIdx = VISHAL_LAT_INDEX; latBearingIdx = VISHAL_LAT_BEARING_INDEX;
                  lonIdx = VISHAL_LON_INDEX; lonBearingIdx = VISHAL_LON_BEARING_INDEX;
                  altIdx = VISHAL_ALT_INDEX;
              }
              lat = parseDMS(le.fields[latIdx]);
              lon = parseDMS(le.fields[lonIdx]);
              alt = stod(le.fields[altIdx]);
              if (lat < 0)
                  throw invalid_argument("latitude values in DMS format must be positive.");
              if (lon < 0)
                  throw invalid_argument("longitude values in DMS format must be positive.");
              string latBearing = le.fields[latBearingIdx];
              string lonBearing = le.fields[lonBearingIdx];
              if (latBearing != "N" && latBearing != "S")
                  throw domain_error("Ill-formed data field: " + latBearing + " is an invalid bearing indicator.");
              if (lonBearing != "E" && lonBearing != "W")
                  throw domain_error("Ill-formed data field: " + lonBearing + " is an invalid bearing indicator.");
              if (latBearing == "S") lat = -lat;
              if (lonBearing == "W") lon = -lon;
          }
      }
      catch (const invalid_argument& e)
      {
          throw domain_error(string("Ill-formed data field: ") + e.what());
      }

      try
      {
          return Waypoint(lat, lon, alt);
      }
      catch (const invalid_argument& e)
      {
          throw domain_error(string("Ill-formed data field: ") + e.what());
      }
  }

  std::vector<GPS::Waypoint> parseAndInterpretLog(std::istream& log, std::ostream& skippedEntries)
  {
      std::vector<GPS::Waypoint> waypoints;
      std::string line;
      char c;
      while (log.get(c))
      {
          if (c == '@')
          {
              line = "@";
              while (log.get(c) && c != ';')
                  line += c;
              if (c == ';') line += ';';
              if (!hasValidStructure(line))
              {
                  skippedEntries << "Log entry has invalid structure: " << line << std::endl;
                  continue;
              }
              if (actualChecksum(line) != expectedChecksum(line))
              {
                  skippedEntries << "Log entry has invalid checksum: " << line << std::endl;
                  continue;
              }
              try
              {
                  LogEntry entry = parseLogEntry(line);
                  if (!hasCorrectNumberOfFields(entry))
                  {
                      skippedEntries << "Log entry has incorrect number of fields: " << line << std::endl;
                      continue;
                  }
                  waypoints.push_back(interpretLogEntry(entry));
              }
              catch (const std::domain_error&)
              {
                  skippedEntries << "Invalid data in log entry: " << line << std::endl;
                  continue;
              }
          }
      }
      return waypoints;
  }

} // end NTUD namespace

} // end GPS namespace
