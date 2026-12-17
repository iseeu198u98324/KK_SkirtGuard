using System;
using System.Collections.Generic;
using System.IO;
using System.Xml;
using System.Xml.Serialization;

namespace SkirtGuard
{
    public class ChainChoice
    {
        public string Key = "";
        public string Group = "Custom";
        public int Order;
        public bool Closed;
    }
    public class OutfitProfile
    {
        public bool Enabled = true;
        public float Margin = -1;
        public float Strength = -1;
        public List<ChainChoice> Chains = new List<ChainChoice>();
        public List<string> Excluded = new List<string>();
        public static OutfitProfile Read(string xml)
        {
            if (string.IsNullOrEmpty(xml)) return new OutfitProfile();
            using (StringReader text = new StringReader(xml))
            using (XmlReader reader = XmlReader.Create(text, new XmlReaderSettings { ProhibitDtd = true, XmlResolver = null }))
                return (OutfitProfile)new XmlSerializer(typeof(OutfitProfile)).Deserialize(reader);
        }
        public string Write()
        {
            using (StringWriter writer = new StringWriter(System.Globalization.CultureInfo.InvariantCulture))
            { new XmlSerializer(typeof(OutfitProfile)).Serialize(writer, this); return writer.ToString(); }
        }
    }
}
